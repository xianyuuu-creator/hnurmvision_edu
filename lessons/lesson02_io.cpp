#include "io_context.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace training::io {
namespace {
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
// 姿态匹配的最大时间差（秒）：图像与 IMU 正常错位 ≤2 帧 ≈ 0.07s @26-30Hz，
// 0.1s 覆盖 3 帧，超过即认为姿态过期、本帧不作处理。
constexpr double kMaxVisionAgeS = 0.1;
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
        // 姿态历史（时间同步修复）：按 header.stamp 升序插入，固定容量。
        // 消息几乎总按序到达；乱序时插入仍保持有序，匹配逻辑不受影响。
        VisionSample sample;
        sample.stamp = rclcpp::Time(msg->header.stamp);
        sample.msg = *msg;
        const double yaw = msg->yaw * kDegToRad;
        const double pitch = -msg->pitch * kDegToRad;  // 接口 pitch 方向相反
        const double roll = msg->roll * kDegToRad;
        sample.q = training::vision_sync::pose_from_yxz(yaw, pitch, roll);
        auto pos = std::lower_bound(
            vision_history.begin(), vision_history.end(), sample.stamp,
            [](const VisionSample& s, const rclcpp::Time& t) {
              return s.stamp < t;
            });
        vision_history.insert(pos, std::move(sample));
        while (vision_history.size() > kVisionHistorySize) {
          vision_history.pop_front();
        }
      });
}

std::optional<SensorData> IoContext::read() {
  rclcpp::spin_some(node);

  if (!latest_image || vision_history.empty()) {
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
  data.ros_image_stamp_ns = image_ros_time.nanoseconds();  // 诊断：与 /tf 真值比对用

  // 时间同步（修复 C10 世界坐标漂移）：图像与 VisionRecvData 都带仿真器
  // 时钟的时间戳，直接以秒为单位匹配；按图像采集时刻在姿态历史中
  // 精确命中 / SLERP 插值 / 最近样本（受 kMaxVisionAgeS 约束）。
  // 禁止使用独立回调的最新姿态值。
  std::vector<vision_sync::Sample> samples;
  samples.reserve(vision_history.size());
  for (const VisionSample& s : vision_history) {
    samples.push_back({s.stamp.seconds(), s.q});
  }
  std::size_t matched_index = 0;
  if (!vision_sync::match_pose(samples, image_ros_time.seconds(),
                               kMaxVisionAgeS, &data.imu_q, &matched_index)) {
    // 姿态不可用（历史为空或全部过期）：本帧不作处理，等新姿态到达。
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return std::nullopt;
  }
  data.bullet_speed =
      vision_history[matched_index].msg.bullet_speed.data;
  // 与图像时刻匹配的云台自身角度（诊断用，命令同参考系）。
  data.gimbal_yaw_rad = vision_history[matched_index].msg.yaw * kDegToRad;
  data.gimbal_pitch_rad =
      -vision_history[matched_index].msg.pitch * kDegToRad;

  // 仿真器发布 rgb8；step 是每一行的字节数，用它构造可以兼容行末填充。
  const cv::Mat rgb(image_msg.height, image_msg.width, CV_8UC3,
                    image_msg.data.data(), image_msg.step);
  if (image_msg.encoding == "bgr8") {
    data.image = rgb.clone();
  } else {
    cv::cvtColor(rgb, data.image, cv::COLOR_RGB2BGR);
  }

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
      !vision_history.empty() &&
      vision_history.back().msg.work_mode.data == 0;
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
  vision_history.clear();
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

}  // namespace training::io
