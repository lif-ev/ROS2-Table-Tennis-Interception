#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "hw4_ball_intercept/msg/intercept_prediction.hpp"

namespace {
using Prediction = hw4_ball_intercept::msg::InterceptPrediction;
using Point = geometry_msgs::msg::PointStamped;
using JointState = sensor_msgs::msg::JointState;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;
using Command = std_msgs::msg::Float64;
using AxisPair = std::array<double, 2>;
constexpr std::array<const char *, 2> axes{"slide_y", "slide_z"};
constexpr AxisPair lower{-.57, -.17}, upper{.57, .29};
constexpr double radius = .02;

int64_t ns(const builtin_interfaces::msg::Time &t) { return rclcpp::Time(t).nanoseconds(); }
double seconds(int64_t t) { return static_cast<double>(t) * 1e-9; }

class Control final : public rclcpp::Node {
public:
  Control() : Node("hw4_paddle_control") {
    frame_ = declare_parameter<std::string>("world_frame", "hw4_table_tennis");
    plane_ = declare_parameter<double>("plane_x", .90);
    front_ = declare_parameter<double>("front_x", .92);
    home_z_ = declare_parameter<double>("home_z", 1.02);
    speed_ = {declare_parameter<double>("max_speed_y", 1.65), declare_parameter<double>("max_speed_z", 1.15)};
    accel_ = {declare_parameter<double>("max_accel_y", 9.), declare_parameter<double>("max_accel_z", 7.)};
    const auto file = declare_parameter<std::string>("log_path", "");
    if (!file.empty()) {
      log_.open(file);
      if (!log_) throw std::runtime_error("cannot open controller log");
      log_ << "kind,sim_ns,throw_id,phase,state,image_ns,pred_pub_ns,deadline_ns,goal_y,goal_z,"
        "pos_y,pos_z,vel_y,vel_z,cmd_y,cmd_z\n" << std::setprecision(10);
    }
    for (size_t i=0;i<axes.size();++i) {
      commands_[i] = create_publisher<Command>(std::string("/hw4/paddle/")+axes[i]+"/cmd_vel", 10);
    }
    status_ = create_publisher<Markers>("/hw4/paddle/markers", 8);
    actual_ = create_publisher<Point>("/hw4/paddle/position", 10);
    target_ = create_publisher<Point>("/hw4/paddle/target", 10);
    feedback_ = create_subscription<JointState>("/hw4/paddle/joint_feedback", rclcpp::SensorDataQoS(),
      [this](const JointState &msg) { feedback(msg); });
    if (declare_parameter<bool>("test_mode", false)) {
      test_ = create_subscription<Point>("/hw4/test/paddle_goal", 10, [this](const Point &p) {
        const AxisPair candidate{p.point.y,p.point.z-home_z_};
        if (p.header.frame_id==frame_ && in_range(candidate)) {
          goal_=candidate; active_=true; deadline_=0; phase_=0; write("event", "test_target");
        }
      });
    } else {
      events_ = create_subscription<Prediction>("/hw4/ball/intercept_event", 10,
        [this](const Prediction &p) { handle(p); });
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { tick(); });
  }

private:
  bool in_range(const AxisPair &p) const {
    for (size_t i=0;i<axes.size();++i) if (!std::isfinite(p[i]) || p[i]<lower[i] || p[i]>upper[i]) return false;
    return true;
  }

  void feedback(const JointState &msg) {
    AxisPair pos{},vel{};
    for (size_t i=0;i<axes.size();++i) {
      auto found=std::find(msg.name.begin(),msg.name.end(),axes[i]);
      if (found==msg.name.end()) return;
      const size_t idx=std::distance(msg.name.begin(),found);
      if (idx>=msg.position.size() || idx>=msg.velocity.size() || !std::isfinite(msg.position[idx]) ||
          !std::isfinite(msg.velocity[idx])) return;
      pos[i]=msg.position[idx]; vel[i]=msg.velocity[idx];
    }
    const auto t=ns(msg.header.stamp);
    if (t<=0 || std::abs(seconds(t-now().nanoseconds()))>.1) return;
    feedback_ns_=t; pos_=pos; vel_=vel;
  }

  double minimum_time(size_t i, double target) const {
    const double dx=target-pos_[i];
    const double direction=std::copysign(1.,dx);
    const double v=std::clamp(direction*vel_[i],-speed_[i],speed_[i]);
    const double d=std::abs(dx);
    // Allow contact anywhere within the central 40 mm of the 140 mm plate.
    const double travel=std::max(0.,d-.02);
    const double a=accel_[i], cap=speed_[i];
    const double ramp=(cap-v)/a;
    const double ramp_distance=(v+cap)*ramp/2;
    if (travel <= ramp_distance) return (std::sqrt(v*v+2*a*travel)-v)/a;
    return ramp+(travel-ramp_distance)/cap;
  }

  void handle(const Prediction &p) {
    const auto now_ns=now().nanoseconds();
    const auto image=ns(p.header.stamp), publication=ns(p.published_at);
    const bool early=p.phase==Prediction::PRE_BOUNCE;
    const bool refined=p.phase==Prediction::POST_BOUNCE;
    if (!p.event || !p.valid || p.header.frame_id!=frame_ || (!early && !refined) ||
        p.throw_id==0 || !std::isfinite(p.intercept.x) || std::abs(p.intercept.x-plane_)>.002 ||
        !std::isfinite(p.intercept_velocity.x) || p.intercept_velocity.x<=.15 ||
        !std::isfinite(p.intercept_velocity.y) || !std::isfinite(p.intercept_velocity.z) ||
        (refined && !p.net_observed)) {
      write("event","invalid",p.throw_id,p.phase,image,publication); return;
    }
    if ((early && p.throw_id<=id_) || (refined && (!active_ || p.throw_id!=id_ || phase_>=2))) {
      write("event","duplicate_or_unmatched",p.throw_id,p.phase,image,publication); return;
    }
    // Face X lies one radius beyond the virtual plane. Also handle any small
    // configured offset between the two, using only the predicted velocity.
    const double offset=(front_-radius-p.intercept.x)/p.intercept_velocity.x;
    const int64_t deadline=ns(p.intercept_at)+std::llround(offset*1e9);
    const AxisPair candidate{p.intercept.y+p.intercept_velocity.y*offset,
      p.intercept.z+p.intercept_velocity.z*offset-4.905*offset*offset-home_z_};
    if (!in_range(candidate)) { write("event","out_of_range",p.throw_id,p.phase,image,publication); return; }
    const double remaining=seconds(deadline-now_ns);
    if (publication<=0 || now_ns-publication>150'000'000 || feedback_ns_<=0 ||
        now_ns-feedback_ns_>80'000'000 || remaining<.035 ||
        std::max(minimum_time(0,candidate[0]),minimum_time(1,candidate[1]))+.015>remaining) {
      write("event","late_or_unreachable",p.throw_id,p.phase,image,publication); return;
    }
    id_=p.throw_id; phase_=p.phase; goal_=candidate; deadline_=deadline; active_=true;
    if (early) { early_target_=p.intercept; refined_target_.reset(); }
    else refined_target_=p.intercept;
    write("event", early?"accepted_a":"accepted_b",id_,phase_,image,publication);
    target_->publish(point(goal_,now_ns));
  }

  Point point(const AxisPair &q,int64_t t) const {
    Point p;
    p.header.frame_id=frame_; p.header.stamp=rclcpp::Time(t,RCL_ROS_TIME);
    p.point.x=front_+.008; p.point.y=q[0]; p.point.z=home_z_+q[1]; return p;
  }

  void tick() {
    const int64_t t=now().nanoseconds();
    if (t<tick_ns_) {
      active_=false; id_=0; phase_=0; deadline_=0; feedback_ns_=0;
      goal_={}; issued_={}; trail_.clear();
      early_target_.reset(); refined_target_.reset();
      tick_ns_=t;
    }
    if (t<=0 || t-tick_ns_<8'000'000) return;
    const double dt=std::min(.03,seconds(t-tick_ns_));
    tick_ns_=t;
    const bool has_feedback=feedback_ns_>0 && t-feedback_ns_<80'000'000 && t>=feedback_ns_-10'000'000;
    if (active_ && deadline_>0 && t>deadline_+120'000'000) {
      write("event","return_home",id_,phase_); active_=false; goal_={};
    }
    for (size_t i=0;i<axes.size();++i) {
      double desired=0;
      if (has_feedback) {
        const double error=goal_[i]-pos_[i];
        desired=std::copysign(std::min({speed_[i],16*std::abs(error),std::sqrt(1.7*accel_[i]*std::abs(error))}),error);
      }
      issued_[i]+=std::clamp(desired-issued_[i],-accel_[i]*dt,accel_[i]*dt);
      Command cmd; cmd.data=issued_[i]; commands_[i]->publish(cmd);
    }
    if (!has_feedback) return;
    write("sample",active_?"tracking":"home",id_,phase_);
    actual_->publish(point(pos_,t));
    if (status_->get_subscription_count()) draw(t);
  }

  void draw(int64_t t) {
    Markers array;
    auto make=[&](int id,int type,double r,double g,double b) {
      Marker m; m.header=point(pos_,t).header; m.ns="paddle_control"; m.id=id; m.type=type;
      m.action=Marker::ADD; m.pose.orientation.w=1;
      m.color.r=r; m.color.g=g; m.color.b=b; m.color.a=1.; return m;
    };
    auto actual=make(0,Marker::CUBE,.18,.68,.96);
    actual.pose.position=point(pos_,t).point; actual.scale.x=.016; actual.scale.y=actual.scale.z=.14;
    array.markers.push_back(actual);
    auto target=make(1,Marker::SPHERE,1,.55,.10);
    target.pose.position=point(goal_,t).point; target.scale.x=target.scale.y=target.scale.z=.052;
    if (!active_) target.action=Marker::DELETE;
    array.markers.push_back(target);
    if (active_) {
      if (trail_.size()>=170) trail_.erase(trail_.begin());
      trail_.push_back(actual.pose.position);
    } else trail_.clear();
    auto path=make(2,Marker::LINE_STRIP,.12,.65,.95);
    path.scale.x=.009; path.points=trail_; array.markers.push_back(path);
    auto early=make(3,Marker::SPHERE,.77,.36,1.);
    auto refined=make(4,Marker::SPHERE,.13,1.,.42);
    early.scale.x=early.scale.y=early.scale.z=.053;
    refined.scale.x=refined.scale.y=refined.scale.z=.027;
    early.color.a=.55;
    if (early_target_) early.pose.position=*early_target_;
    else early.action=Marker::DELETE;
    if (refined_target_) refined.pose.position=*refined_target_;
    else refined.action=Marker::DELETE;
    array.markers.push_back(early);
    array.markers.push_back(refined);
    status_->publish(array);
  }

  void write(const char *kind,const char *state,uint64_t id=0,int phase=0,int64_t image=0,int64_t pub=0) {
    if (!log_) return;
    log_ << kind << ',' << now().nanoseconds() << ',' << id << ',' << phase << ',' << state
      << ',' << image << ',' << pub << ',' << deadline_ << ',' << goal_[0] << ',' << goal_[1]+home_z_
      << ',' << pos_[0] << ',' << pos_[1]+home_z_ << ',' << vel_[0] << ',' << vel_[1]
      << ',' << issued_[0] << ',' << issued_[1] << std::endl;
  }

  std::string frame_;
  double plane_{},front_{},home_z_{};
  AxisPair pos_{},vel_{},goal_{},issued_{},speed_{},accel_{};
  std::vector<geometry_msgs::msg::Point> trail_;
  std::optional<geometry_msgs::msg::Point> early_target_,refined_target_;
  int64_t feedback_ns_{},tick_ns_{},deadline_{};
  uint64_t id_{};
  int phase_{};
  bool active_{};
  std::ofstream log_;
  std::array<rclcpp::Publisher<Command>::SharedPtr,2> commands_;
  rclcpp::Publisher<Markers>::SharedPtr status_;
  rclcpp::Publisher<Point>::SharedPtr actual_,target_;
  rclcpp::Subscription<JointState>::SharedPtr feedback_;
  rclcpp::Subscription<Prediction>::SharedPtr events_;
  rclcpp::Subscription<Point>::SharedPtr test_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Control>());
  rclcpp::shutdown();
}
