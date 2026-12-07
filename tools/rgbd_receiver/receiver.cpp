#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

namespace fs = std::filesystem;

int64_t ns(const builtin_interfaces::msg::Time &stamp) {
  return int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
}

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: rgbd_receiver OUTPUT_DIRECTORY\n";
    return 2;
  }
  const fs::path output(argv[1]);
  fs::create_directories(output);
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("hw4_rgbd_receiver");
  auto qos = rclcpp::SensorDataQoS().keep_last(12);
  std::ofstream frames(output / "frames.tsv");
  const auto start = std::chrono::steady_clock::now();
  auto collect = [&](const std::string &label, const sensor_msgs::msg::Image &msg) {
    const auto t = ns(msg.header.stamp);
    std::ofstream image(output / (label + "_" + std::to_string(t) + ".raw"), std::ios::binary);
    image.write(reinterpret_cast<const char *>(msg.data.data()), msg.data.size());
    image.close();
    const auto wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    frames << label << '\t' << t << '\t' << wall << '\t' << msg.width << '\t' << msg.height
           << '\t' << msg.encoding << '\t' << msg.step << '\t' << msg.is_bigendian + 0
           << '\t' << msg.header.frame_id << '\n' << std::flush;
  };
  auto rgb = node->create_subscription<sensor_msgs::msg::Image>("/hw4/rgbd/image", qos,
    [&](sensor_msgs::msg::Image::ConstSharedPtr msg){ collect("rgb", *msg); });
  auto depth = node->create_subscription<sensor_msgs::msg::Image>("/hw4/rgbd/depth_image", qos,
    [&](sensor_msgs::msg::Image::ConstSharedPtr msg){ collect("depth", *msg); });
  bool saved_info = false;
  std::ofstream info_stamps(output / "camera_info_stamps.tsv");
  auto info = node->create_subscription<sensor_msgs::msg::CameraInfo>("/hw4/rgbd/camera_info", qos,
    [&](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
      info_stamps << ns(msg->header.stamp) << '\n' << std::flush;
      if (!saved_info) {
        std::ofstream file(output / "camera_info.yaml");
        file << sensor_msgs::msg::to_yaml(*msg);
        saved_info = true;
      }
    });
  int64_t last_clock = -100000000;
  auto clock = node->create_subscription<rosgraph_msgs::msg::Clock>("/clock", qos,
    [&](rosgraph_msgs::msg::Clock::ConstSharedPtr msg) {
      const auto t = ns(msg->clock);
      if (t >= last_clock+100000000) {
        std::ofstream file(output / "clock.txt");
        file << t << '\n';
        last_clock = t;
      }
    });
  bool discovered = false;
  auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&] {
    if (!discovered && node->count_publishers("/clock") &&
        node->count_publishers("/hw4/rgbd/image") && node->count_publishers("/hw4/rgbd/depth_image") &&
        node->count_publishers("/hw4/rgbd/camera_info")) {
      std::ofstream listing(output / "topics.txt");
      for (const auto &[topic, types] : node->get_topic_names_and_types()) {
        if (topic == "/clock" || topic.rfind("/hw4/rgbd/", 0) == 0) {
          for (const auto &type : types) {
            listing << topic << " [" << type << "]\n";
            std::cout << topic << " [" << type << "]\n";
          }
        }
      }
      std::cout << std::flush;
      std::ofstream(output / "ready.txt") << "Four ROS publishers discovered\n";
      discovered = true;
    }
  });
  std::cout << "Receiver ready" << std::endl;
  rclcpp::spin(node);
  rclcpp::shutdown();
}
