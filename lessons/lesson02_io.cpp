#include "io_context.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <opencv2/imgproc.hpp>

namespace training::io {
namespace {
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
}  // namespace

void IoContext::open() {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  node = rclcpp::Node::make_shared("training_io");

  const auto sensor_qos = rclcpp::SensorDataQoS();
  vision_pub = node->create_publisher<hnurm_interfaces::msg::VisionSendData>(
      "/vision_send_data", sensor_qos);

  // 回调只保存最新一帧，真正的处理放在 read() 里，避免占用 ROS 线程。
  image_sub = node->create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", sensor_qos,
      [this](sensor_msgs::msg::Image::SharedPtr msg) { latest_image = *msg; });

  vision_sub = node->create_subscription<hnurm_interfaces::msg::VisionRecvData>(
      "/vision_receive_data", sensor_qos,
      [this](hnurm_interfaces::msg::VisionRecvData::SharedPtr msg) {
        latest_vision = *msg;
      });
}

std::optional<SensorData> IoContext::read() {
  rclcpp::spin_some(node);

  if (!latest_image || !latest_vision) {
    // 没有新数据时让出 CPU，否则主循环会空转占满一个核。
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return std::nullopt;
  }

  SensorData data;

  // ROS 消息里的时间戳是系统时钟；用“消息年龄”把 steady_clock 对齐到图像时刻，
  // 这样后续跟踪/弹道计算才能和 Clock::now() 比较。
  auto& image_msg = *latest_image;
  const rclcpp::Time image_ros_time(image_msg.header.stamp);
  const rclcpp::Time now_ros_time = node->now();
  const auto age = std::chrono::nanoseconds(
      (now_ros_time - image_ros_time).nanoseconds());
  data.timestamp = Clock::now() - age;

  data.bullet_speed = latest_vision->bullet_speed.data;

  // 仿真器发布 rgb8；step 是每一行的字节数，用它构造可以兼容行末填充。
  const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                    image_msg.data.data(), image_msg.step);
  if (image_msg.encoding == "bgr8") {
    data.image = rgb.clone();
  } else {
    cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
  }

  // 仿真接口的 roll/pitch/yaw 是 YXZ 欧拉角：yaw 绕 Y、pitch 绕 X、roll 绕 Z。
  // 接口中的 pitch 方向与 Eigen 的右手旋转相反，所以这里取负号。
  const double yaw = latest_vision->yaw * kDegToRad;
  const double pitch = -latest_vision->pitch * kDegToRad;
  const double roll = latest_vision->roll * kDegToRad;
  const Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());
  data.imu_q =
      Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);
  data.imu_q.normalize();

  // 一帧只处理一次；下一帧到来前 read() 返回 nullopt。
  latest_image.reset();
  return data;
}

void IoContext::write(const Command& command) {
  hnurm_interfaces::msg::VisionSendData msg;
  msg.header.stamp = node->now();
  msg.header.frame_id = "gimbal_link";
  msg.target_distance = 0.0;
  msg.yaw = 0.0f;
  msg.pitch = 0.0f;

  const bool valid_command =
      std::isfinite(command.yaw) && std::isfinite(command.pitch);
  const bool auto_aim =
      latest_vision.has_value() && latest_vision->work_mode.data == 0;
  const bool should_control = auto_aim && valid_command && command.control;

  if (!should_control) {
    msg.target_state.data = 0;  // LOST_TARGET
  } else if (command.shoot && config.allow_fire) {
    msg.target_state.data = 2;  // FIRE
  } else {
    msg.target_state.data = 1;  // CONVERGING
  }

  if (should_control) {
    // 角度接口使用度；yaw 先归一化到 [-π, π]，避免 180° 附近来回跳变。
    msg.yaw = static_cast<float>(
        std::remainder(command.yaw, 2.0 * kPi) * kRadToDeg);
    msg.pitch = static_cast<float>(-command.pitch * kRadToDeg);
  }

  vision_pub->publish(msg);
}

void IoContext::close() {
  if (vision_pub && node) {
    hnurm_interfaces::msg::VisionSendData msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = "gimbal_link";
    msg.target_state.data = 0;  // LOST_TARGET
    msg.target_distance = 0.0;
    vision_pub->publish(msg);
  }

  image_sub.reset();
  vision_sub.reset();
  vision_pub.reset();
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

}  // namespace training::io
