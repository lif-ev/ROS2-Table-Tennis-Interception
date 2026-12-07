#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "hw4_ball_intercept/msg/intercept_prediction.hpp"

namespace {
using Point = geometry_msgs::msg::PointStamped;
using Prediction = hw4_ball_intercept::msg::InterceptPrediction;
using Markers = visualization_msgs::msg::MarkerArray;
namespace fs = std::filesystem;

int64_t ns(const builtin_interfaces::msg::Time &time) {
  return rclcpp::Time(time).nanoseconds();
}

class Monitor final : public rclcpp::Node {
public:
  Monitor(const fs::path &out, bool interrupted) : Node("hw4_intercept_monitor"), out_(out),
    points_(out/"points.csv"), predictions_(out/"predictions.csv"), events_(out/"events.csv"),
    markers_(out/"markers.csv") {
    if (!points_ || !predictions_ || !events_ || !markers_) throw std::runtime_error("open evaluation logs");
    points_ << "stamp_ns,receive_ns,x,y,z,passed\n" << std::setprecision(12);
    for (auto *f : {&predictions_, &events_}) {
      *f << "stamp_ns,publish_ns,receive_ns,throw_id,phase,valid,event,status,samples,rmse_m,plane_x,"
        "has_first,first_ns,first_x,first_y,first_z,vin_x,vin_y,vin_z,"
        "trajectory_ns,traj_x,traj_y,traj_z,traj_vx,traj_vy,traj_vz,"
        "has_net,net_ns,net_x,net_y,net_z,net_clear,net_observed,"
        "has_second,second_on_table,second_ns,second_x,second_y,second_z,"
        "intercept_ns,x,y,z,vx,vy,vz,remaining_s\n" << std::setprecision(12);
    }
    markers_ << "stamp_ns,id,type,action,point_count,x,y,z\n" << std::setprecision(12);
    if (interrupted) relay_ = create_publisher<Point>("/hw4/test/intercept_interrupted", 30);
    input_ = create_subscription<Point>("/hw4/ball/position", 30, [this](const Point &p) {
      const int64_t t = ns(p.header.stamp);
      const bool passed = !relay_ || t < 340'000'000 || t > 490'000'000;
      points_ << t << ',' << now().nanoseconds() << ',' << p.point.x << ',' << p.point.y << ','
        << p.point.z << ',' << passed << std::endl;
      if (relay_ && passed) relay_->publish(p);
    });
    pred_ = create_subscription<Prediction>("/hw4/ball/intercept_prediction", 50,
      [this](const Prediction &p) { record(predictions_, p); });
    event_ = create_subscription<Prediction>("/hw4/ball/intercept_event", 10,
      [this](const Prediction &p) { record(events_, p); });
    marks_ = create_subscription<Markers>("/hw4/ball/intercept_markers", 20, [this](const Markers &a) {
      for (const auto &m : a.markers) {
        markers_ << ns(m.header.stamp) << ',' << m.id << ',' << m.type << ',' << m.action << ','
          << m.points.size() << ',' << m.pose.position.x << ',' << m.pose.position.y << ','
          << m.pose.position.z << '\n';
      }
      markers_.flush();
    });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      if (!ready_ && input_->get_publisher_count() && pred_->get_publisher_count() &&
          event_->get_publisher_count() && marks_->get_publisher_count() && count_publishers("/clock") &&
          (!relay_ || relay_->get_subscription_count())) {
        std::ofstream(out_/"ready.txt") << "ready\n";
        ready_ = true;
      }
      std::ofstream(out_/"clock.tmp") << now().nanoseconds() << '\n';
      fs::rename(out_/"clock.tmp", out_/"clock.txt");
    });
  }

private:
  void record(std::ofstream &out, const Prediction &p) {
    const auto vec = [&](const auto &q) { out << ',' << q.x << ',' << q.y << ',' << q.z; };
    out << ns(p.header.stamp) << ',' << ns(p.published_at) << ',' << now().nanoseconds() << ','
      << p.throw_id << ',' << unsigned(p.phase) << ',' << p.valid << ',' << p.event << ',' << p.status
      << ',' << p.sample_count << ',' << p.fit_rmse_m << ',' << p.plane_x_m << ',' << p.has_first
      << ',' << ns(p.first_at);
    vec(p.first_landing); vec(p.incoming_velocity);
    out << ',' << ns(p.trajectory_at);
    vec(p.trajectory_center); vec(p.trajectory_velocity);
    out << ',' << p.has_net_crossing << ',' << ns(p.net_at);
    vec(p.net_center);
    out << ',' << p.net_clear << ',' << p.net_observed << ',' << p.has_second << ','
      << p.second_on_table << ',' << ns(p.second_at);
    vec(p.second_landing);
    out << ',' << ns(p.intercept_at);
    vec(p.intercept); vec(p.intercept_velocity);
    out << ',' << p.remaining_s << std::endl;
  }

  fs::path out_;
  std::ofstream points_, predictions_, events_, markers_;
  bool ready_{};
  rclcpp::Publisher<Point>::SharedPtr relay_;
  rclcpp::Subscription<Point>::SharedPtr input_;
  rclcpp::Subscription<Prediction>::SharedPtr pred_, event_;
  rclcpp::Subscription<Markers>::SharedPtr marks_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() != 3) throw std::invalid_argument("usage: intercept_monitor OUTPUT MODE [--ros-args ...]");
  rclcpp::spin(std::make_shared<Monitor>(args[1], args[2] == "interruption"));
  rclcpp::shutdown();
}
