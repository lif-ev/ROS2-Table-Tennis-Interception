// Independent ROS-side evaluator. Remap the predictor input to the relay only
// for the observation-interruption experiment.
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "hw4_ball_prediction/msg/landing_prediction.hpp"

namespace {
using Point = geometry_msgs::msg::PointStamped;
using Prediction = hw4_ball_prediction::msg::LandingPrediction;
using Markers = visualization_msgs::msg::MarkerArray;
namespace fs = std::filesystem;

class Monitor final : public rclcpp::Node {
public:
  Monitor(const fs::path &out, bool interrupt) : Node("hw4_prediction_monitor"), out_(out),
    observations_(out / "points.csv"), predictions_(out / "predictions.csv"),
    decisions_(out / "decisions.csv"), markers_(out / "markers.csv") {
    if (!observations_ || !predictions_ || !decisions_ || !markers_) {
      throw std::runtime_error("could not open evaluation logs");
    }
    observations_ << "stamp_ns,receive_ns,x,y,z,passed\n" << std::setprecision(12);
    for (auto *file : {&predictions_, &decisions_}) {
      *file << "stamp_ns,publish_ns,receive_ns,contact_ns,x,y,z,region,intersection,valid,decision,throw_id,"
        "samples,span_s,rmse_m,stable_count,status\n" << std::setprecision(12);
    }
    markers_ << "stamp_ns,id,action,index,x,y,z\n" << std::setprecision(12);
    if (interrupt) relay_ = create_publisher<Point>("/hw4/test/interrupted_position", 30);
    input_ = create_subscription<Point>("/hw4/ball/position", 30, [this](const Point &m) {
      const int64_t stamp = rclcpp::Time(m.header.stamp).nanoseconds();
      const bool passed = !relay_ || stamp < 68'000'000 || stamp >= 225'000'000;
      observations_ << stamp << ',' << now().nanoseconds() << ',' << m.point.x << ','
        << m.point.y << ',' << m.point.z << ',' << passed << std::endl;
      if (relay_ && passed) relay_->publish(m);
    });
    predicted_ = create_subscription<Prediction>("/hw4/ball/prediction", 50,
      [this](const Prediction &m) { record(predictions_, m); });
    decided_ = create_subscription<Prediction>("/hw4/ball/decision", 10,
      [this](const Prediction &m) { record(decisions_, m); });
    visual_ = create_subscription<Markers>("/hw4/ball/prediction_markers", 20, [this](const Markers &m) {
      for (const auto &marker : m.markers) {
        const auto stamp = rclcpp::Time(marker.header.stamp).nanoseconds();
        const auto write = [&](size_t i, const auto &p) {
          markers_ << stamp << ',' << marker.id << ',' << marker.action << ',' << i << ','
            << p.x << ',' << p.y << ',' << p.z << '\n';
        };
        if (marker.points.empty()) write(0, marker.pose.position);
        for (size_t i = 0; i < marker.points.size(); ++i) write(i, marker.points[i]);
      }
      markers_.flush();
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      if (!ready_ && input_->get_publisher_count() && predicted_->get_publisher_count() &&
          decided_->get_publisher_count() && visual_->get_publisher_count() &&
          count_publishers("/clock") && (!relay_ || relay_->get_subscription_count())) {
        std::ofstream(out_ / "ready.txt") << "ready\n";
        ready_ = true;
      }
      std::ofstream(out_ / "clock.tmp") << now().nanoseconds() << '\n';
      fs::rename(out_ / "clock.tmp", out_ / "clock.txt");
    });
  }

private:
  void record(std::ofstream &file, const Prediction &m) {
    file << rclcpp::Time(m.header.stamp).nanoseconds() << ',' << rclcpp::Time(m.published_at).nanoseconds()
      << ',' << now().nanoseconds() << ',' << rclcpp::Time(m.contact_at).nanoseconds() << ','
      << m.landing.x << ',' << m.landing.y << ',' << m.landing.z << ',' << unsigned(m.region) << ','
      << m.has_intersection << ',' << m.valid << ',' << m.decision << ',' << m.throw_id << ','
      << m.sample_count << ',' << m.span_s << ',' << m.rmse_m << ',' << m.stable_count << ',' << m.status
      << std::endl;
  }

  fs::path out_;
  bool ready_{};
  std::ofstream observations_, predictions_, decisions_, markers_;
  rclcpp::Publisher<Point>::SharedPtr relay_;
  rclcpp::Subscription<Point>::SharedPtr input_;
  rclcpp::Subscription<Prediction>::SharedPtr predicted_, decided_;
  rclcpp::Subscription<Markers>::SharedPtr visual_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() != 3) throw std::invalid_argument("usage: prediction_monitor OUTPUT MODE [--ros-args ...]");
  rclcpp::spin(std::make_shared<Monitor>(args[1], args[2] == "interruption"));
  rclcpp::shutdown();
}
