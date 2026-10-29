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

data.imu_q =
    Eigen::Quaterniond(
        yaw_rotation * pitch_rotation * roll_rotation);


  latest_image.reset();
  return data;
}

void IoContext::write(const Command& command) {
  (void)command;
}

void IoContext::close() {
}
}  // namespace training::io
