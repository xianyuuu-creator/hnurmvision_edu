#include "io_context.hpp"
#include <chrono>
#include <thread>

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
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  return std::nullopt;
}

void IoContext::write(const Command& command) {
  (void)command;
}

void IoContext::close() {
}
}  // namespace training::io
