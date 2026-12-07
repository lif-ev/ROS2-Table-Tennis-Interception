#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Point = geometry_msgs::msg::PointStamped;
using Marker = visualization_msgs::msg::Marker;
constexpr double pi = 3.14159265358979323846;

int64_t stamp_ns(const builtin_interfaces::msg::Time &time) {
  return int64_t(time.sec) * 1000000000 + time.nanosec;
}

struct Frame {
  Image::ConstSharedPtr rgb;
  Image::ConstSharedPtr depth;
  Info::ConstSharedPtr info;
};

struct Ball {
  cv::Point2f center;
  float radius;
  double quality;
};

struct Measurement {
  Ball ball;
  double depth_m;
  size_t depth_samples;
  cv::Vec3d surface_world;
  cv::Vec3d center_world;
};

cv::Matx33d rotation(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  return cv::Matx33d(cy,-sy,0, sy,cy,0, 0,0,1) *
         cv::Matx33d(cp,0,sp, 0,1,0, -sp,0,cp) *
         cv::Matx33d(1,0,0, 0,cr,-sr, 0,sr,cr);
}

std::vector<Ball> find_balls(const cv::Mat &mask) {
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<Ball> candidates;
  for (const auto &contour : contours) {
    const auto area = cv::contourArea(contour);
    if (area < 12 || area > 1500) continue;
    const auto perimeter = cv::arcLength(contour, true);
    const auto box = cv::boundingRect(contour);
    const double circularity = 4*pi*area/(perimeter*perimeter);
    if (circularity < 0.50 || std::min(box.width,box.height) < 5 ||
        double(std::max(box.width,box.height))/std::min(box.width,box.height) > 1.6) continue;
    cv::Point2f center;
    float radius = 0;
    cv::minEnclosingCircle(contour, center, radius);
    candidates.push_back({center, radius, circularity * std::sqrt(area)});
  }
  std::sort(candidates.begin(), candidates.end(), [](const Ball &a, const Ball &b){return a.quality>b.quality;});
  return candidates;
}

std::optional<std::pair<double,size_t>> robust_depth(const cv::Mat &depth, const Ball &ball,
                                                    double min_depth, double max_depth) {
  const double roi = std::max(1.5, ball.radius * 0.48);
  std::vector<double> samples;
  size_t inside = 0;
  for (int y = std::max(0, int(std::floor(ball.center.y-roi))); y <= std::min(depth.rows-1,int(std::ceil(ball.center.y+roi))); ++y) {
    for (int x = std::max(0, int(std::floor(ball.center.x-roi))); x <= std::min(depth.cols-1,int(std::ceil(ball.center.x+roi))); ++x) {
      const double dx = x-ball.center.x, dy = y-ball.center.y;
      if (dx*dx+dy*dy > roi*roi) continue;
      ++inside;
      const double value = depth.at<float>(y,x);
      if (std::isfinite(value) && value > min_depth && value < max_depth) samples.push_back(value);
    }
  }
  if (samples.size() < 4 || samples.size()*2 < inside) return std::nullopt;
  std::sort(samples.begin(), samples.end());
  // Require a depth cluster covering at least half of the ROI. Isolated nearer pixels
  // and far-background values are discarded. Prefer the nearer cluster on equal support.
  size_t begin = 0, best_begin = 0, best_size = 0;
  for (size_t end = 0; end < samples.size(); ++end) {
    while (samples[end]-samples[begin] > 0.012) ++begin;
    if (end-begin+1 > best_size) {best_begin = begin; best_size = end-begin+1;}
  }
  if (best_size < 4 || best_size*2 < inside) return std::nullopt;
  const double median = (samples[best_begin+(best_size-1)/2] + samples[best_begin+best_size/2])/2;
  return std::pair<double,size_t>{median,best_size};
}
}

class BallVision : public rclcpp::Node {
public:
  BallVision() : Node("hw4_ball_vision") {
    const auto xyz = declare_parameter<std::vector<double>>("camera_xyz_m", {-1.55,-2.05,2.20});
    const auto rpy = declare_parameter<std::vector<double>>("camera_rpy_rad", {0.,0.39,1.04});
    const auto lower = declare_parameter<std::vector<int64_t>>("hsv_min", {4,130,90});
    const auto upper = declare_parameter<std::vector<int64_t>>("hsv_max", {32,255,255});
    const auto depth_limits = declare_parameter<std::vector<double>>("depth_limits_m", {0.15,8.0});
    if (xyz.size()!=3 || rpy.size()!=3 || lower.size()!=3 || upper.size()!=3 || depth_limits.size()!=2) {
      throw std::invalid_argument("invalid calibration array size");
    }
    translation_ = {xyz[0],xyz[1],xyz[2]};
    optical_to_world_ = rotation(rpy[0],rpy[1],rpy[2]) * cv::Matx33d(0,0,1, -1,0,0, 0,-1,0);
    hsv_low_ = {double(lower[0]),double(lower[1]),double(lower[2])};
    hsv_high_ = {double(upper[0]),double(upper[1]),double(upper[2])};
    depth_min_ = depth_limits[0]; depth_max_ = depth_limits[1];
    optical_frame_ = declare_parameter<std::string>("optical_frame", "hw4_rgbd_optical");
    world_frame_ = declare_parameter<std::string>("world_frame", "hw4_table_tennis");
    radius_m_ = declare_parameter<double>("ball_radius_m", 0.02);
    evidence_dir_ = declare_parameter<std::string>("evidence_dir", "");
    evidence_stride_ = std::max<int64_t>(1, declare_parameter<int64_t>("evidence_stride", 12));
    if (!(depth_min_>0 && depth_max_>depth_min_ && radius_m_>0)) throw std::invalid_argument("invalid geometry parameters");
    if (!evidence_dir_.empty()) {
      std::filesystem::create_directories(evidence_dir_);
      csv_.open(std::filesystem::path(evidence_dir_)/"observations.csv");
      if (!csv_) throw std::runtime_error("cannot open observations.csv");
      csv_ << "stamp_ns,wall_s,status,process_ms,u_px,v_px,radius_px,depth_m,depth_samples,raw_x,raw_y,raw_z,x,y,z\n";
      csv_ << std::setprecision(12);
    }
    const auto input = rclcpp::SensorDataQoS().keep_last(12);
    point_ = create_publisher<Point>("/hw4/ball/position", rclcpp::QoS(10));
    annotated_ = create_publisher<Image>("/hw4/ball/annotated", rclcpp::SensorDataQoS());
    mask_ = create_publisher<Image>("/hw4/ball/mask", rclcpp::SensorDataQoS());
    marker_ = create_publisher<Marker>("/hw4/ball/marker", rclcpp::QoS(5));
    rgb_ = create_subscription<Image>("/hw4/rgbd/image", input, [this](Image::ConstSharedPtr msg){
      const auto stamp = stamp_ns(msg->header.stamp);
      if (stamp > last_stamp_) { pending_[stamp].rgb = std::move(msg); process_if_ready(stamp); }
    });
    depth_ = create_subscription<Image>("/hw4/rgbd/depth_image", input, [this](Image::ConstSharedPtr msg){
      const auto stamp = stamp_ns(msg->header.stamp);
      if (stamp > last_stamp_) { pending_[stamp].depth = std::move(msg); process_if_ready(stamp); }
    });
    info_ = create_subscription<Info>("/hw4/rgbd/camera_info", input, [this](Info::ConstSharedPtr msg){
      const auto stamp = stamp_ns(msg->header.stamp);
      if (stamp > last_stamp_) { pending_[stamp].info = std::move(msg); process_if_ready(stamp); }
    });
    clock_ = create_subscription<rosgraph_msgs::msg::Clock>("/clock", input, [this](const rosgraph_msgs::msg::Clock &msg){
      const auto now = stamp_ns(msg.clock);
      if (now+100000000 < last_clock_) { pending_.clear(); last_stamp_ = -1; }
      last_clock_ = now;
    });
    RCLCPP_INFO(get_logger(), "Exact RGB/depth/info stamp join. Publishing /hw4/ball/position in %s",world_frame_.c_str());
  }

private:
  void process_if_ready(int64_t stamp) {
    const auto it = pending_.find(stamp);
    if (it->second.rgb && it->second.depth && it->second.info) {
      auto frame = std::move(it->second);
      pending_.erase(pending_.begin(), std::next(it));
      last_stamp_ = stamp;
      process(frame,stamp);
    }
    while (pending_.size() > 24) pending_.erase(pending_.begin());
  }

  void process(const Frame &frame, int64_t stamp) {
    const auto start = std::chrono::steady_clock::now();
    std::string status = "invalid_calibration";
    cv::Mat bgr, mask;
    std::optional<Measurement> result;
    const auto &info = *frame.info;
    const auto &header = frame.rgb->header;
    if (header.frame_id == optical_frame_ && frame.depth->header.frame_id == optical_frame_ &&
        info.header.frame_id == optical_frame_ && frame.rgb->width == frame.depth->width &&
        frame.rgb->height == frame.depth->height && info.width == frame.rgb->width &&
        info.height == frame.rgb->height && info.k[0]>0 && info.k[4]>0 &&
        std::isfinite(info.k[2]) && std::isfinite(info.k[5]) && frame.depth->encoding == "32FC1") {
      try {
        bgr = cv_bridge::toCvShare(frame.rgb,"bgr8")->image;
        const auto depth_owner = cv_bridge::toCvShare(frame.depth,"32FC1");
        cv::Mat hsv;
        cv::cvtColor(bgr,hsv,cv::COLOR_BGR2HSV);
        cv::inRange(hsv,hsv_low_,hsv_high_,mask);
        auto candidates = find_balls(mask);
        status = candidates.empty() ? "no_ball" : "invalid_depth";
        for (const auto &ball : candidates) {
          const auto value = robust_depth(depth_owner->image,ball,depth_min_,depth_max_);
          if (!value) continue;
          const auto [z,count] = *value;
          // OpenCV contour indices identify pixels; this simulated raster samples their centers.
          const cv::Vec3d ray((ball.center.x+0.5-info.k[2])/info.k[0],
                              (ball.center.y+0.5-info.k[5])/info.k[4],1.0);
          const double expected_radius_px = radius_m_ * (info.k[0]+info.k[4])/2 / z;
          if (ball.radius < 0.55*expected_radius_px || ball.radius > 1.65*expected_radius_px) continue;
          const cv::Vec3d surface = ray*z;
          const cv::Vec3d corrected = surface + ray*(radius_m_/cv::norm(ray));
          result = Measurement{ball,z,count,translation_+optical_to_world_*surface,
                               translation_+optical_to_world_*corrected};
          status = "ok";
          break;
        }
      } catch (const std::exception &e) {
        status = "invalid_image";
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Image rejected: %s",e.what());
      }
    }
    Marker marker;
    marker.header = header;
    marker.header.frame_id = world_frame_;
    marker.ns = "ball_center";
    if (result) {
      Point point;
      point.header = marker.header;
      point.point.x = result->center_world[0]; point.point.y = result->center_world[1]; point.point.z = result->center_world[2];
      point_->publish(point);
      marker.type = Marker::SPHERE;
      marker.action = Marker::ADD;
      marker.pose.position = point.point;
      marker.pose.orientation.w = 1;
      marker.scale.x = marker.scale.y = marker.scale.z = 2*radius_m_;
      marker.color.r = 1; marker.color.g = 0.48; marker.color.a = 1;
      marker.lifetime.nanosec = 120000000;
      marker_->publish(marker);
      marker_visible_ = true;
    } else if (marker_visible_) {
      marker.action = Marker::DELETE;
      marker_->publish(marker);
      marker_visible_ = false;
    }
    const auto now = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double,std::milli>(now-start).count();
    if (csv_) {
      csv_ << stamp << ',' << std::chrono::duration<double>(now-session_start_).count() << ',' << status << ',' << ms;
      if (result) {
        const auto &m = *result;
        csv_ << ',' << m.ball.center.x+0.5 << ',' << m.ball.center.y+0.5 << ',' << m.ball.radius
             << ',' << m.depth_m << ',' << m.depth_samples;
        for (auto axis : {0,1,2}) csv_ << ',' << m.surface_world[axis];
        for (auto axis : {0,1,2}) csv_ << ',' << m.center_world[axis];
      } else { csv_ << ",,,,,,,,,,,"; }
      csv_ << '\n' << std::flush;
    }
    ++frame_count_;
    const bool save = !evidence_dir_.empty() && (frame_count_ == 1 || frame_count_%evidence_stride_ == 0);
    const bool live = frame_count_%3 == 0 && (annotated_->get_subscription_count() || mask_->get_subscription_count());
    if ((!save && !live) || bgr.empty() || mask.empty()) return;
    auto overlay = bgr.clone();
    if (result) {
      const auto &m = *result;
      cv::circle(overlay,m.ball.center,cvRound(m.ball.radius+2),{0,255,0},2,cv::LINE_AA);
      cv::drawMarker(overlay,m.ball.center,{0,255,0},cv::MARKER_CROSS,9,1,cv::LINE_AA);
      cv::putText(overlay,cv::format("World center (m): %.3f, %.3f, %.3f",m.center_world[0],m.center_world[1],m.center_world[2]),
                  {20,40},cv::FONT_HERSHEY_SIMPLEX,0.72,{255,255,255},2,cv::LINE_AA);
    } else {
      cv::putText(overlay,status,{20,40},cv::FONT_HERSHEY_SIMPLEX,0.72,{255,255,255},2,cv::LINE_AA);
    }
    if (live) {
      annotated_->publish(*cv_bridge::CvImage(header,"bgr8",overlay).toImageMsg());
      mask_->publish(*cv_bridge::CvImage(header,"mono8",mask).toImageMsg());
    }
    if (save) {
      const auto stem = (std::filesystem::path(evidence_dir_)/std::to_string(stamp)).string();
      cv::imwrite(stem+"_annotated.png",overlay,{cv::IMWRITE_PNG_COMPRESSION,1});
      cv::imwrite(stem+"_mask.png",mask,{cv::IMWRITE_PNG_COMPRESSION,1});
    }
  }

  std::map<int64_t,Frame> pending_;
  int64_t last_stamp_ = -1, last_clock_ = -1, frame_count_ = 0, evidence_stride_ = 12;
  bool marker_visible_ = false;
  double depth_min_, depth_max_, radius_m_;
  cv::Vec3d translation_;
  cv::Matx33d optical_to_world_;
  cv::Scalar hsv_low_, hsv_high_;
  std::string optical_frame_, world_frame_, evidence_dir_;
  std::ofstream csv_;
  const std::chrono::steady_clock::time_point session_start_ = std::chrono::steady_clock::now();
  rclcpp::Subscription<Image>::SharedPtr rgb_,depth_;
  rclcpp::Subscription<Info>::SharedPtr info_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<Point>::SharedPtr point_;
  rclcpp::Publisher<Marker>::SharedPtr marker_;
  rclcpp::Publisher<Image>::SharedPtr annotated_,mask_;
};

int main(int argc,char **argv) {
  cv::setNumThreads(2);
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<BallVision>());
  rclcpp::shutdown();
}
