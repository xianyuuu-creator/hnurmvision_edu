#include "io_context.hpp"
#include <chrono>
#include <thread>
#include <opencv2/imgproc.hpp>
#include <cmath>

namespace training::io {
void IoContext::open() {

  if(!rclcpp::ok()){
    rclcpp::init(0,nullptr);
  }

  node=rclcpp::Node::make_shared("training_io");

  auto sensor_qos=rclcpp::SensorDataQoS();
  vision_pub=node->create_publisher<hnurm_interfaces::msg::VisionSendData>(
    "/vision_send_data", sensor_qos);

  image_sub=node->create_subscription<sensor_msgs::msg::Image>("/image_raw",sensor_qos,
    [this](sensor_msgs::msg::Image::SharedPtr msg) {latest_image=*msg;});
  
  vision_sub=node->create_subscription<hnurm_interfaces::msg::VisionRecvData>(
    "/vision_receive_data",sensor_qos,[this](
      hnurm_interfaces::msg::VisionRecvData::SharedPtr msg) {latest_vision = *msg;});

}

std::optional<SensorData> IoContext::read() {

  rclcpp::spin_some(node);

  if(!latest_image||!latest_vision){
    return std::nullopt;
  }

  SensorData data;

  const auto& stamp = latest_image->header.stamp;
  rclcpp::Time image_ros_time(stamp);
  rclcpp::Time now_ros_time = node->now();
  auto delay = std::chrono::nanoseconds((now_ros_time - image_ros_time).nanoseconds());
  data.timestamp = Clock::now() - delay;

  data.bullet_speed=latest_vision->bullet_speed.data;

  cv::Mat rgb(latest_image->height,latest_image->width,CV_8UC3,latest_image->data.data());
  cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);

  const double yaw=latest_vision->yaw * M_PI / 180.0;
  const double pitch=-latest_vision->pitch * M_PI / 180.0;
  const double roll=latest_vision->roll * M_PI / 180.0;
  Eigen::AngleAxisd yaw_rotation(yaw, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd pitch_rotation(pitch, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd roll_rotation(roll, Eigen::Vector3d::UnitZ());

  data.imu_q =Eigen::Quaterniond(yaw_rotation * pitch_rotation * roll_rotation);

  latest_image.reset();
  return data;
}

void IoContext::write(const Command& command) {

  hnurm_interfaces::msg::VisionSendData msg;
  msg.header.stamp = node->now();
  msg.header.frame_id = "gimbal_link";

  bool valid_input = latest_vision.has_value();
  bool valid_command =std::isfinite(command.yaw) &&std::isfinite(command.pitch);
  bool auto_aim =valid_input &&latest_vision->work_mode.data == 0;
  bool should_control =valid_input &&auto_aim && valid_command && command.control;

if (!should_control) {
  msg.target_state.data = 0;
}
else if (command.shoot && config.allow_fire) {
  msg.target_state.data = 2;
}
else {
  msg.target_state.data = 1;
} 

 if (should_control) {
    msg.pitch = -command.pitch * 180.0 / M_PI;
    const double yaw =std::remainder(command.yaw, 2.0 * M_PI);
        msg.target_distance = 0.0;

  vision_pub->publish(msg);

}
}

void IoContext::close() {
  if (vision_pub && node) {
    hnurm_interfaces::msg::VisionSendData msg;

    msg.header.stamp = node->now();
    msg.header.frame_id = "gimbal_link";
    msg.target_state.data = 0;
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
