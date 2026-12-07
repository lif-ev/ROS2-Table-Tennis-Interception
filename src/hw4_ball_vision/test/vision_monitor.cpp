#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker.hpp>

using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Point = geometry_msgs::msg::PointStamped;
int64_t ns(const builtin_interfaces::msg::Time &stamp) {
  return int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
}

int main(int argc, char **argv) {
  if (argc != 2 && argc != 3) return 2;
  const std::filesystem::path out(argv[1]);
  std::filesystem::create_directories(out);
  const bool inject_nan = argc == 3 && std::string(argv[2]) == "invalid";
  const bool monitor_visuals = argc == 3 && std::string(argv[2]) == "visual";
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("hw4_vision_monitor");
  std::ofstream inputs(out/"inputs.csv"), outputs(out/"points.csv");
  inputs << "stream,stamp_ns\n" << std::flush;
  outputs << "stamp_ns,frame,wall_s,x,y,z\n" << std::flush;
  outputs.precision(14);
  const auto start = std::chrono::steady_clock::now();
  const auto qos = rclcpp::SensorDataQoS().keep_last(18);
  auto pub_rgb = inject_nan ? node->create_publisher<Image>("/hw4/test/rgb", qos) : nullptr;
  auto pub_dep = inject_nan ? node->create_publisher<Image>("/hw4/test/depth", qos) : nullptr;
  auto pub_info = inject_nan ? node->create_publisher<Info>("/hw4/test/info", qos) : nullptr;
  auto rgb = node->create_subscription<Image>("/hw4/rgbd/image", qos, [&](Image::ConstSharedPtr m){
    inputs << "rgb," << ns(m->header.stamp) << '\n' << std::flush;
    if (pub_rgb) pub_rgb->publish(*m);
  });
  auto depth = node->create_subscription<Image>("/hw4/rgbd/depth_image", qos, [&](Image::ConstSharedPtr m){
    inputs << "depth," << ns(m->header.stamp) << '\n' << std::flush;
    if (pub_dep && m->encoding=="32FC1") {
      auto invalid = *m;
      // IEEE 754 all-bits-one is NaN in either byte order.
      std::fill(invalid.data.begin(),invalid.data.end(),255);
      pub_dep->publish(invalid);
    }
  });
  auto info = node->create_subscription<Info>("/hw4/rgbd/camera_info", qos, [&](Info::ConstSharedPtr m){
    inputs << "info," << ns(m->header.stamp) << '\n' << std::flush;
    if (pub_info) pub_info->publish(*m);
  });
  auto pos = node->create_subscription<Point>("/hw4/ball/position", 20, [&](Point::ConstSharedPtr m){
    outputs << ns(m->header.stamp) << ',' << m->header.frame_id << ','
            << std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count() << ','
            << m->point.x << ',' << m->point.y << ',' << m->point.z << '\n' << std::flush;
  });
  std::ofstream visual;
  rclcpp::Subscription<Image>::SharedPtr overlay, mask;
  rclcpp::Subscription<visualization_msgs::msg::Marker>::SharedPtr marker;
  if (monitor_visuals) {
    visual.open(out/"visual_messages.csv");
    visual << "stream,stamp_ns,frame,format,width,height,bytes\n";
    auto image_sub = [&](const std::string &stream) {
      return node->create_subscription<Image>("/hw4/ball/"+stream,qos,[&,stream](Image::ConstSharedPtr m){
        visual << stream << ',' << ns(m->header.stamp) << ',' << m->header.frame_id << ','
               << m->encoding << ',' << m->width << ',' << m->height << ',' << m->data.size() << '\n' << std::flush;
      });
    };
    overlay = image_sub("annotated");
    mask = image_sub("mask");
    marker = node->create_subscription<visualization_msgs::msg::Marker>("/hw4/ball/marker",10,[&](const visualization_msgs::msg::Marker &m){
      visual << "marker," << ns(m.header.stamp) << ',' << m.header.frame_id << ','
             << (m.action==visualization_msgs::msg::Marker::DELETE ? "delete" : "add")
             << ",0,0,0\n" << std::flush;
    });
  }
  int64_t last_time = -100000000;
  auto clock = node->create_subscription<rosgraph_msgs::msg::Clock>("/clock", qos, [&](const rosgraph_msgs::msg::Clock &m){
    const auto t = ns(m.clock);
    if (t >= last_time+50000000) {
      std::ofstream(out/"clock.txt") << t << '\n';
      last_time = t;
    }
  });
  bool ready = false;
  auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&] {
    if (!ready && node->count_publishers("/hw4/ball/position") && node->count_publishers("/clock") &&
        node->count_publishers("/hw4/rgbd/image") && node->count_publishers("/hw4/rgbd/depth_image") &&
        node->count_publishers("/hw4/rgbd/camera_info")) {
      std::ofstream file(out/"topics.txt");
      for (const auto &[name,types] : node->get_topic_names_and_types()) {
        if (name == "/clock" || name.rfind("/hw4/",0)==0) {
          for (const auto &type : types) file << name << " [" << type << "]\n";
        }
      }
      std::ofstream(out/"ready.txt") << "camera and vision publishers discovered\n";
      ready = true;
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
