#pragma once
#include "config.hpp"
#include "types.hpp"
#include "vision_sync.hpp"
#include <deque>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <hnurm_interfaces/msg/vision_recv_data.hpp>
#include <hnurm_interfaces/msg/vision_send_data.hpp>

namespace training::io {

// 一条带时间戳的云台姿态历史（图像时刻匹配用）。
// 时间戳 = 消息 header.stamp（仿真器时钟）；q = 由 roll/pitch/yaw 换算的姿态。
struct VisionSample {
  rclcpp::Time stamp;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  hnurm_interfaces::msg::VisionRecvData msg;
};

struct IoContext {
  Config config;

  rclcpp::Node::SharedPtr node;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub;
  rclcpp::Subscription<hnurm_interfaces::msg::VisionRecvData>::SharedPtr vision_sub;
  rclcpp::Publisher<hnurm_interfaces::msg::VisionSendData>::SharedPtr vision_pub;

  std::optional<sensor_msgs::msg::Image> latest_image;
  // 姿态历史（按 stamp 升序）。固定容量，覆盖图像与 IMU 的最大时间错位
  // （≤2 帧 ≈ 0.07s @26-30Hz）与回调抖动；更早的样本直接丢弃。
  static constexpr std::size_t kVisionHistorySize = 16;
  std::deque<VisionSample> vision_history;

  void open();
  std::optional<SensorData> read();
  void write(const Command& command);
  void close();
};
}  // namespace training::io
