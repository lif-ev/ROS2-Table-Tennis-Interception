#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "hw4_ball_prediction/msg/landing_prediction.hpp"
#include "hw4_ballistics/ballistics.hpp"

namespace {
using Point = geometry_msgs::msg::Point;
using Observation = geometry_msgs::msg::PointStamped;
using Prediction = hw4_ball_prediction::msg::LandingPrediction;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;
using hw4_ballistics::Fit;
using hw4_ballistics::Sample;
using hw4_ballistics::fit_ballistic;
using hw4_ballistics::gravity;
using hw4_ballistics::half_x;
using hw4_ballistics::half_y;
using hw4_ballistics::nanoseconds;
using hw4_ballistics::seconds;
using hw4_ballistics::table_z;
using hw4_ballistics::touch_z;

uint8_t region(const Point &p) {
  if (std::abs(p.x) > half_x || std::abs(p.y) > half_y) return Prediction::NONE;
  if (p.x < -half_x / 3.0) return Prediction::LEFT;
  if (p.x <= half_x / 3.0) return Prediction::CENTER;
  return Prediction::RIGHT;
}

class BallPrediction final : public rclcpp::Node {
public:
  BallPrediction() : Node("hw4_ball_prediction") {
    frame_ = declare_parameter<std::string>("world_frame", "hw4_table_tennis");
    const int min_samples = declare_parameter<int>("min_samples", 5);
    const int stable_predictions = declare_parameter<int>("stable_predictions", 3);
    min_span_ = positive("min_span_s", 0.065);
    window_ = positive("window_s", 0.35);
    max_gap_ = positive("max_gap_s", 0.085);
    max_rmse_ = positive("max_rmse_m", 0.005);
    max_change_ = positive("max_landing_change_m", 0.020);
    min_lead_ = positive("min_lead_s", 0.055);
    min_motion_ = positive("min_motion_m", 0.016);
    arm_height_ = positive("arm_height_m", 0.90);
    quiet_height_ = positive("quiet_height_m", 0.85);
    quiet_ = positive("quiet_s", 0.35);
    guard_ = positive("rebound_guard_s", 0.90);
    if (min_samples < 2 || stable_predictions < 1 || window_ < min_span_ ||
        arm_height_ <= quiet_height_ || quiet_height_ <= touch_z || quiet_ <= max_gap_) {
      throw std::invalid_argument("inconsistent trajectory parameters");
    }
    min_samples_ = static_cast<size_t>(min_samples);
    stable_required_ = static_cast<unsigned>(stable_predictions);
    predictions_ = create_publisher<Prediction>("/hw4/ball/prediction", 30);
    decisions_ = create_publisher<Prediction>("/hw4/ball/decision", 10);
    markers_ = create_publisher<Markers>("/hw4/ball/prediction_markers", 10);
    input_ = create_subscription<Observation>("/hw4/ball/position", 30,
      [this](const Observation &msg) { observe(msg); });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] { watchdog(); });
  }

private:
  enum class Phase { idle, tracking, finished };

  double positive(const std::string &name, double value) {
    const double configured = declare_parameter<double>(name, value);
    if (!std::isfinite(configured) || configured <= 0) throw std::invalid_argument(name);
    return configured;
  }

  void clear_fit() {
    samples_.clear();
    previous_.reset();
    stable_ = 0;
  }

  void rearm() {
    phase_ = Phase::idle;
    impact_ = 0;
    locked_ = false;
    clear_fit();
  }

  Prediction status(const std::string &reason) const {
    Prediction p;
    if (last_stamp_ > 0) p.header.stamp = rclcpp::Time(last_stamp_, RCL_ROS_TIME);
    p.header.frame_id = frame_;
    p.throw_id = throw_id_;
    p.sample_count = samples_.size();
    if (samples_.size() >= 2) p.span_s = seconds(samples_.back().stamp - samples_.front().stamp);
    p.rmse_m = -1;
    p.status = reason;
    return p;
  }

  void publish(Prediction p, const std::optional<Fit> &fit = {}, double until = 0) {
    // Sample the same simulation clock as the bridge immediately before publishing.
    const rclcpp::Time sent = now();
    p.published_at = sent;
    if (p.valid && seconds(rclcpp::Time(p.contact_at).nanoseconds() - sent.nanoseconds()) < min_lead_) {
      p.valid = false;
      p.region = Prediction::NONE;
      p.stable_count = 0;
      p.status = "insufficient_lead";
      previous_.reset();
      stable_ = 0;
    }
    if (p.valid && !locked_ && stable_ >= stable_required_) {
      p.decision = true;
      locked_ = true;
      p.status = "decision";
      decisions_->publish(p);
    }
    predictions_->publish(p);
    draw(p, fit, until);
  }

  void watchdog() {
    const int64_t clock = now().nanoseconds();
    if (clock < last_clock_) {
      rearm();
      last_stamp_ = last_elevated_ = 0;
      reported_gap_ = false;
      if (clock > 0) publish(status("clock_reset"));
    }
    last_clock_ = clock;
    if (clock <= 0) return;
    if (phase_ == Phase::tracking && impact_ > 0 && clock - impact_ > nanoseconds(max_gap_)) {
      finish(impact_);
    }
    if (phase_ == Phase::finished && clock >= impact_ + nanoseconds(guard_) &&
        clock - last_elevated_ >= nanoseconds(quiet_)) {
      rearm();
      publish(status("rearmed"));
    }
    if (reported_gap_ || seconds(clock - last_stamp_) <= max_gap_) return;
    reported_gap_ = true;
    clear_fit();
    publish(status(last_stamp_ == 0 ? "no_observation" : "observation_gap"));
  }

  void finish(int64_t touch) {
    impact_ = touch;
    phase_ = Phase::finished;
    clear_fit();
    publish(status("flight_finished"));
  }

  void observe(const Observation &msg) {
    watchdog();
    const int64_t stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    const auto &p = msg.point;
    if (msg.header.frame_id != frame_ || stamp <= last_stamp_ || last_clock_ <= 0 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        stamp - last_clock_ > nanoseconds(max_gap_) || last_clock_ - stamp > nanoseconds(max_gap_)) return;

    if (seconds(stamp - last_stamp_) > max_gap_) clear_fit();
    last_stamp_ = stamp;
    reported_gap_ = false;
    if (p.z > quiet_height_) last_elevated_ = stamp;
    if (phase_ == Phase::finished) return;
    if (phase_ == Phase::idle) {
      if (p.z < arm_height_) return;
      ++throw_id_;
      phase_ = Phase::tracking;
    }
    // The last credible impact deadline survives short dropouts and a locked
    // decision. Contact and pose truth are deliberately outside this node.
    if (p.z <= touch_z || (impact_ > 0 && stamp >= impact_)) {
      finish(impact_ > 0 ? std::min(impact_, stamp) : stamp);
      return;
    }
    samples_.push_back({stamp, {p.x, p.y, p.z}});
    while (seconds(stamp - samples_.front().stamp) > window_) samples_.pop_front();
    update(stamp);
  }

  void update(int64_t stamp) {
    Prediction p = status("collecting");
    if (samples_.size() < min_samples_ || p.span_s < min_span_) {
      publish(p);
      return;
    }
    Fit fit = fit_ballistic(samples_);
    p.rmse_m = fit.rmse;
    const auto &first = samples_.front().xyz;
    double moved = 0;
    for (const auto &sample : samples_) {
      moved = std::max(moved, std::hypot(sample.xyz[0] - first[0], sample.xyz[1] - first[1],
        sample.xyz[2] - first[2]));
    }
    const double vz = fit.velocity[2];
    const double discriminant = vz * vz + 2 * gravity * (fit.origin[2] - touch_z);
    double until = 0;
    if (moved < min_motion_) p.status = "stationary";
    else if (!std::isfinite(fit.rmse) || fit.rmse > max_rmse_) p.status = "high_residual";
    else if (!std::isfinite(discriminant) || discriminant <= 0) p.status = "no_descending_intersection";
    else {
      const double root = std::sqrt(discriminant);
      // Equivalent positive descending root, without subtracting nearly equal numbers.
      until = vz < 0 ? 2 * (fit.origin[2] - touch_z) / (root - vz) : (vz + root) / gravity;
      if (until > 0 && until <= 3.0) {
        const int64_t contact = stamp + nanoseconds(until);
        impact_ = contact;
        p.has_intersection = true;
        p.contact_at = rclcpp::Time(contact, RCL_ROS_TIME);
        p.landing = fit.at(until);
        p.landing.z = table_z;
        p.region = region(p.landing);
        p.valid = p.region != Prediction::NONE;
        p.status = !p.valid ? "outside_table" : locked_ ? "already_locked" : "predicting";
      } else p.status = "no_future_intersection";
    }
    if (p.valid) {
      const bool close = previous_ && previous_->region == p.region &&
        std::hypot(p.landing.x - previous_->landing.x, p.landing.y - previous_->landing.y) <= max_change_;
      stable_ = close ? stable_ + 1 : 1;
      previous_ = p;
    } else {
      previous_.reset();
      stable_ = 0;
    }
    p.stable_count = stable_;
    publish(p, fit, until);
  }

  void draw(const Prediction &p, const std::optional<Fit> &fit, double until) {
    if (markers_->get_subscription_count() == 0) return;
    Markers array;
    for (int id = 0; id < 3; ++id) {
      Marker marker;
      marker.header = p.header;
      marker.ns = "ball_prediction";
      marker.id = id;
      marker.action = Marker::DELETE;
      marker.pose.orientation.w = 1;
      marker.color.a = 1;
      if (id == 0 && !samples_.empty()) {
        marker.action = Marker::ADD;
        marker.type = Marker::SPHERE_LIST;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.025;
        marker.color.r = 1; marker.color.g = 0.53;
        for (const Sample &sample : samples_) {
          Point point;
          point.x = sample.xyz[0]; point.y = sample.xyz[1]; point.z = sample.xyz[2];
          marker.points.push_back(point);
        }
      } else if (id == 1 && fit && p.has_intersection) {
        marker.action = Marker::ADD;
        marker.type = Marker::LINE_STRIP;
        marker.scale.x = 0.012;
        marker.color.g = 0.8; marker.color.b = 1;
        for (int i = 0; i <= 24; ++i) marker.points.push_back(fit->at(until * i / 24.0));
      } else if (id == 2 && p.has_intersection) {
        marker.action = Marker::ADD;
        marker.type = Marker::SPHERE;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.06;
        marker.color.r = p.valid ? 0.15 : 1.0;
        marker.color.g = p.valid ? 1.0 : 0.20;
        marker.pose.position = p.landing;
        marker.pose.position.z += 0.03;
      }
      array.markers.push_back(marker);
    }
    markers_->publish(array);
  }

  std::string frame_;
  size_t min_samples_{};
  unsigned stable_required_{}, stable_{};
  double min_span_{}, window_{}, max_gap_{}, max_rmse_{}, max_change_{}, min_lead_{};
  double min_motion_{}, arm_height_{}, quiet_height_{}, quiet_{}, guard_{};
  Phase phase_{Phase::idle};
  uint64_t throw_id_{};
  int64_t last_stamp_{}, last_clock_{}, impact_{}, last_elevated_{};
  bool locked_{}, reported_gap_{};
  std::deque<Sample> samples_;
  std::optional<Prediction> previous_;
  rclcpp::Publisher<Prediction>::SharedPtr predictions_, decisions_;
  rclcpp::Publisher<Markers>::SharedPtr markers_;
  rclcpp::Subscription<Observation>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BallPrediction>());
  rclcpp::shutdown();
}
