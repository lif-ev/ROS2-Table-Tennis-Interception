#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "hw4_ballistics/ballistics.hpp"
#include "hw4_ball_intercept/msg/intercept_prediction.hpp"

namespace {
using namespace hw4_ballistics;
using Observation = geometry_msgs::msg::PointStamped;
using VectorMsg = geometry_msgs::msg::Vector3;
using Prediction = hw4_ball_intercept::msg::InterceptPrediction;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;

constexpr double radius = .02;
constexpr double net_thickness = .013;
constexpr double net_half_width = .915;
constexpr double net_top = .9125;
constexpr double net_face = net_thickness/2 + radius;
constexpr double impact_margin = .022;

struct Impact {
  int64_t stamp;
  Point center;
  Vector incoming;
  bool on_table;
};

int64_t ns(const builtin_interfaces::msg::Time &time) {
  return rclcpp::Time(time).nanoseconds();
}

builtin_interfaces::msg::Time stamp(int64_t n) {
  return rclcpp::Time(n, RCL_ROS_TIME);
}

VectorMsg vector_msg(const Vector &v) {
  VectorMsg msg;
  msg.x = v[0]; msg.y = v[1]; msg.z = v[2];
  return msg;
}

Vector velocity(const Fit &fit, double t) {
  return {fit.velocity[0], fit.velocity[1], fit.velocity[2] - gravity*t};
}

bool on_table(const Point &p) { return std::abs(p.x) <= half_x && std::abs(p.y) <= half_y; }

std::optional<double> table_root(const Fit &fit, bool descending) {
  const double vz = fit.velocity[2];
  const double discr = vz*vz + 2*gravity*(fit.origin[2] - touch_z);
  if (discr <= 0 || !std::isfinite(discr)) return {};
  return (vz + (descending ? 1 : -1)*std::sqrt(discr))/gravity;
}

class Intercept final : public rclcpp::Node {
public:
  Intercept() : Node("hw4_ball_intercept") {
    frame_ = declare_parameter<std::string>("world_frame", "hw4_table_tennis");
    plane_ = declare_parameter<double>("plane_x_m", 1.0);
    e_ = declare_parameter<double>("restitution", .772);
    ratio_ = declare_parameter<double>("horizontal_scale", 1.0);
    gap_ = declare_parameter<double>("gap_s", .085);
    pre_n_ = declare_parameter<int>("pre_min_samples", 5);
    post_n_ = declare_parameter<int>("post_min_samples", 4);
    pre_span_ = declare_parameter<double>("pre_min_span_s", .065);
    post_span_ = declare_parameter<double>("post_min_span_s", .048);
    rmse_ = declare_parameter<double>("max_rmse_m", .006);
    change_ = declare_parameter<double>("stable_change_m", .020);
    lead_ = declare_parameter<double>("min_remaining_s", .030);
    if (!(plane_ > net_face && plane_ <= half_x && e_ > 0 && e_ <= 1 && ratio_ > 0 && ratio_ <= 1 &&
          pre_n_ >= 2 && post_n_ >= 2 && gap_ > 0 && pre_span_ > 0 && post_span_ > 0 &&
          pre_span_ < .3 && post_span_ < .3 && rmse_ > 0 && change_ > 0 && lead_ > 0)) {
      throw std::invalid_argument("invalid interception parameters");
    }
    results_ = create_publisher<Prediction>("/hw4/ball/intercept_prediction", 30);
    events_ = create_publisher<Prediction>("/hw4/ball/intercept_event", 10);
    markers_ = create_publisher<Markers>("/hw4/ball/intercept_markers", 10);
    input_ = create_subscription<Observation>("/hw4/ball/position", 30,
      [this](const Observation &p) { observe(p); });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] { watchdog(); });
  }

private:
  enum class Phase { idle, incoming, rebound, finished };

  void clear_window() {
    samples_.clear(); previous_.reset(); stable_ = 0;
  }

  void reset() {
    phase_ = Phase::idle;
    clear_window();
    impact_.reset(); approach_.reset(); early_.reset();
    early_locked_ = corrected_locked_ = net_observed_ = false;
    second_deadline_ = 0;
  }

  Prediction status(const std::string &reason) const {
    Prediction p;
    p.header.frame_id = frame_;
    if (last_ > 0) p.header.stamp = stamp(last_);
    p.throw_id = id_;
    p.phase = phase_ == Phase::incoming ? Prediction::PRE_BOUNCE :
      phase_ == Phase::rebound ? Prediction::POST_BOUNCE : 0;
    p.status = reason;
    p.sample_count = samples_.size();
    p.fit_rmse_m = -1;
    p.plane_x_m = plane_;
    p.net_observed = net_observed_;
    if (impact_) {
      p.has_first = true;
      p.first_at = stamp(impact_->stamp);
      p.first_landing = impact_->center;
      p.first_landing.z = table_z;
      p.incoming_velocity = vector_msg(impact_->incoming);
    }
    return p;
  }

  void finish(const std::string &reason) {
    publish(status(reason));
    phase_ = Phase::finished;
    finished_at_ = clock_;
    clear_window();
  }

  void watchdog() {
    const int64_t time = now().nanoseconds();
    if (time < clock_) {
      reset(); last_ = last_high_ = 0; gap_noted_ = false;
    }
    clock_ = time;
    if (time <= 0) return;
    if (phase_ == Phase::finished && seconds(time - finished_at_) >= .90 &&
        seconds(time - last_high_) >= .35) reset();
    if (phase_ == Phase::rebound && second_deadline_ && seconds(time - second_deadline_) > .07) {
      finish("flight_complete");
    }
    if (phase_ != Phase::idle && phase_ != Phase::finished && seconds(time - last_) > .40) {
      finish("track_lost");
    }
    if (!gap_noted_ && seconds(time - last_) > gap_) {
      gap_noted_ = true;
      clear_window();
      publish(status(last_ == 0 ? "no_observation" : "observation_gap"));
    }
  }

  void observe(const Observation &msg) {
    watchdog();
    const int64_t t = ns(msg.header.stamp);
    const Point &p = msg.point;
    if (msg.header.frame_id != frame_ || t <= last_ || clock_ <= 0 ||
        std::abs(seconds(t-clock_)) > gap_ || !std::isfinite(p.x) ||
        !std::isfinite(p.y) || !std::isfinite(p.z)) return;
    if (seconds(t-last_) > gap_) clear_window();
    last_ = t;
    gap_noted_ = false;
    if (p.z > .85) last_high_ = t;
    if (phase_ == Phase::finished) return;
    if (phase_ == Phase::idle) {
      if (p.x >= -net_face || p.z < .87) return;
      ++id_;
      phase_ = Phase::incoming;
    }
    if (phase_ == Phase::incoming && impact_ && seconds(t-impact_->stamp) >= -impact_margin) {
      if (!impact_->on_table || impact_->center.x >= -net_face) {
        finish("first_outside_serving_side");
        return;
      }
      phase_ = Phase::rebound;
      clear_window();
    }
    if (phase_ == Phase::rebound && seconds(t-impact_->stamp) < impact_margin) {
      publish(status("contact_window_excluded"));
      return;
    }
    if (phase_ == Phase::rebound && (p.z < touch_z-.018 ||
        (second_deadline_ && seconds(t-second_deadline_) >= -.012))) {
      finish("flight_complete");
      return;
    }
    samples_.push_back({t, {p.x, p.y, p.z}});
    while (seconds(t-samples_.front().stamp) > .30) samples_.pop_front();
    update(t);
  }

  void update(int64_t t) {
    const bool pre = phase_ == Phase::incoming;
    Prediction p = status(pre ? "collecting_incoming" : "collecting_rebound");
    if (samples_.size() < static_cast<size_t>(pre ? pre_n_ : post_n_) ||
        seconds(t-samples_.front().stamp) < (pre ? pre_span_ : post_span_)) {
      publish(p);
      return;
    }
    const Fit fit = fit_ballistic(samples_);
    p.fit_rmse_m = fit.rmse;
    if (!std::isfinite(fit.rmse) || fit.rmse > rmse_) {
      p.status = "high_residual";
      publish(p);
      return;
    }
    if (pre) {
      const double forward = samples_.back().xyz[0] - samples_.front().xyz[0];
      const auto first = table_root(fit, true);
      if (!first || *first <= 0 || *first > 1.5 || fit.velocity[0] < .15 || forward < .022) {
        p.status = "no_incoming_flight";
        publish(p);
        return;
      }
      const Point center = fit.at(*first);
      impact_ = Impact{t+nanoseconds(*first), center, velocity(fit, *first), on_table(center)};
      approach_ = fit;
      approach_t_ = *first;
      p = status("first_outside_serving_side");
      p.fit_rmse_m = fit.rmse;
      if (!impact_->on_table || center.x >= -net_face) {
        publish(p);
        return;
      }
      const auto &v = impact_->incoming;
      const Fit bounce{{center.x, center.y, touch_z}, {ratio_*v[0], ratio_*v[1], -e_*v[2]}, fit.rmse};
      characterize(p, bounce, impact_->stamp, false);
      publish(p);
      return;
    }

    const auto from = table_root(fit, false);
    if (!from || *from >= 0 || *from < -.85 ||
        std::abs(seconds(t-impact_->stamp) + *from) > .065 || fit.velocity[0] < .15) {
      p.status = "unconfirmed_rebound";
      publish(p);
      return;
    }
    characterize(p, fit, t, true);
    if (p.has_second) second_deadline_ = ns(p.second_at);
    if (p.net_clear && samples_.back().xyz[0] > net_face) net_observed_ = true;
    p.net_observed = net_observed_;
    if (p.valid && !net_observed_) {
      p.valid = false;
      p.status = "awaiting_visual_net_exit";
    }
    publish(p);
  }

  void characterize(Prediction &p, const Fit &fit, int64_t anchor, bool corrected) const {
    p.trajectory_at = stamp(anchor);
    p.trajectory_center = fit.at(0);
    p.trajectory_velocity = vector_msg(fit.velocity);
    const auto second = table_root(fit, true);
    const double vx = fit.velocity[0];
    if (!second || *second <= 0 || vx < .15) {
      p.status = "no_receiving_flight";
      return;
    }
    p.has_second = true;
    p.second_at = stamp(anchor+nanoseconds(*second));
    p.second_landing = fit.at(*second);
    p.second_on_table = on_table(p.second_landing);
    p.second_landing.z = table_z;
    const double net = -fit.origin[0]/vx;
    const double enter = net-net_face/vx, exit = net+net_face/vx;
    if (exit >= *second || (!corrected && enter < 0)) {
      p.status = "cannot_reach_net";
      return;
    }
    p.has_net_crossing = true;
    p.net_at = stamp(anchor+nanoseconds(net));
    p.net_center = fit.at(net);
    const Point a = fit.at(enter), b = fit.at(exit);
    // For a parabolic arc the minimum height over the slab is at an end.
    p.net_clear = std::max(std::abs(a.y),std::abs(b.y)) + radius <= net_half_width &&
      std::min(a.z,b.z) - radius > net_top;
    if (!p.net_clear) {
      p.status = "net_clearance_failed";
      return;
    }
    const double crossing = (plane_ - fit.origin[0])/vx;
    if (crossing <= 0) {
      p.status = "plane_already_passed";
      return;
    }
    if (crossing >= *second) {
      p.status = "second_descent_before_plane";
      return;
    }
    const Point target = fit.at(crossing);
    if (!on_table(target) || target.z <= touch_z || target.z > 2.3) {
      p.status = "intercept_outside_workspace";
      return;
    }
    p.intercept_at = stamp(anchor+nanoseconds(crossing));
    p.intercept = target;
    p.intercept_velocity = vector_msg(velocity(fit, crossing));
    p.valid = true;
    p.status = corrected ? "visual_correction" : "bounce_model";
  }

  void publish(Prediction p) {
    p.published_at = now();
    if (ns(p.intercept_at) > 0) p.remaining_s = seconds(ns(p.intercept_at)-ns(p.published_at));
    if (p.valid && (p.remaining_s < lead_ ||
        (p.phase == Prediction::PRE_BOUNCE && ns(p.published_at) >= ns(p.first_at)))) {
      p.valid = false;
      p.status = "insufficient_lead";
    }
    if (p.valid) {
      const bool close = previous_ && previous_->phase == p.phase &&
        std::hypot(previous_->intercept.x-p.intercept.x, previous_->intercept.y-p.intercept.y,
          previous_->intercept.z-p.intercept.z) <= change_ &&
        std::abs(seconds(ns(previous_->intercept_at)-ns(p.intercept_at))) <= .025;
      stable_ = close ? stable_+1 : 1;
      previous_ = p;
      const bool pre = p.phase == Prediction::PRE_BOUNCE;
      bool &locked = pre ? early_locked_ : corrected_locked_;
      if (stable_ >= (pre ? 3 : 2) && !locked) {
        p.event = true;
        locked = true;
        events_->publish(p);
      }
      if (pre && (!early_ || p.event || !early_locked_)) early_ = p;
    } else {
      previous_.reset(); stable_ = 0;
    }
    results_->publish(p);
    draw(p);
  }

  void draw(const Prediction &p) {
    if (!markers_->get_subscription_count()) return;
    Markers all;
    auto start = [&](int id, int type, double r, double g, double b, double size) {
      Marker m;
      m.header = p.header; m.ns = "interception"; m.id = id;
      m.type = type; m.action = Marker::ADD; m.pose.orientation.w = 1;
      m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1;
      m.scale.x = m.scale.y = m.scale.z = size;
      return m;
    };
    auto add = [&](Marker m, bool visible) {
      if (!visible) m.action = Marker::DELETE;
      all.markers.push_back(m);
    };
    auto arc = [](Marker &m, const Fit &fit, double end) {
      for (int i = 0; i <= 28; ++i) m.points.push_back(fit.at(end*i/28.));
    };
    auto draw_rebound = [&](Marker &m, const Prediction &estimate) {
      const auto &o = estimate.trajectory_center;
      const auto &v = estimate.trajectory_velocity;
      arc(m, Fit{{o.x, o.y, o.z}, {v.x, v.y, v.z}}, seconds(ns(estimate.second_at)-ns(estimate.trajectory_at)));
    };
    auto obs = start(0, Marker::SPHERE_LIST, 1,.48,.05,.024);
    for (const Sample &s : samples_) {
      Point q; q.x=s.xyz[0]; q.y=s.xyz[1]; q.z=s.xyz[2]; obs.points.push_back(q);
    }
    add(obs, !samples_.empty());
    auto incoming = start(1, Marker::LINE_STRIP, .1,.75,1,.014);
    if (approach_) arc(incoming, *approach_, approach_t_);
    add(incoming, approach_.has_value());
    auto first = start(2, Marker::SPHERE, .15,.8,1,.055);
    first.pose.position = p.first_landing; first.pose.position.z += .0275;
    add(first, p.has_first);
    auto early = start(3, Marker::LINE_STRIP, .8,.45,1,.013);
    const Prediction *a = early_ ? &*early_ : p.phase == Prediction::PRE_BOUNCE ? &p : nullptr;
    if (a && a->has_second) draw_rebound(early, *a);
    add(early, a && a->has_second);
    auto correction = start(4, Marker::LINE_STRIP, .18,1,.40,.017);
    if (p.phase == Prediction::POST_BOUNCE && p.has_second) draw_rebound(correction, p);
    add(correction, !correction.points.empty());
    auto net = start(5, Marker::CUBE, .75,.78,.90,1);
    net.pose.position.z = (table_z+net_top)/2;
    net.scale.x=net_thickness; net.scale.y=2*net_half_width; net.scale.z=net_top-table_z; net.color.a=.45;
    add(net, true);
    auto plane = start(6, Marker::CUBE, .25,.7,1,1);
    plane.pose.position.x=plane_; plane.pose.position.z=1.22;
    plane.scale.x=.006; plane.scale.y=2*half_y; plane.scale.z=.92; plane.color.a=.14;
    add(plane, true);
    auto target = start(7, Marker::SPHERE, 1,1,.05,.055);
    target.pose.position = p.intercept;
    add(target, p.valid);
    auto second = start(8, Marker::SPHERE, 1,.25,.3,.055);
    second.pose.position = p.second_landing; second.pose.position.z += .0275;
    add(second, p.has_second);
    markers_->publish(all);
  }

  std::string frame_;
  double plane_{}, e_{}, ratio_{}, gap_{}, pre_span_{}, post_span_{}, rmse_{}, change_{}, lead_{};
  int pre_n_{}, post_n_{}, stable_{};
  int64_t clock_{}, last_{}, last_high_{}, finished_at_{}, second_deadline_{};
  uint64_t id_{};
  bool gap_noted_{}, early_locked_{}, corrected_locked_{}, net_observed_{};
  Phase phase_{Phase::idle};
  std::optional<Impact> impact_;
  std::optional<Fit> approach_;
  double approach_t_{};
  std::optional<Prediction> previous_, early_;
  std::deque<Sample> samples_;
  rclcpp::Publisher<Prediction>::SharedPtr results_, events_;
  rclcpp::Publisher<Markers>::SharedPtr markers_;
  rclcpp::Subscription<Observation>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Intercept>());
  rclcpp::shutdown();
}
