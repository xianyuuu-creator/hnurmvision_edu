#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <array>
#include <chrono>

namespace training {
using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
constexpr double kPi = 3.14159265358979323846;

// IO 提供的算法输入；错误、连接状态和设备模式留在 IO 层。
struct CameraCalibration {
  cv::Mat matrix; // 3x3 CV_64F，相机光学坐标系
  cv::Mat distortion;
  Eigen::Matrix3d camera_to_gimbal = Eigen::Matrix3d::Identity();
  Eigen::Vector3d camera_to_gimbal_translation = Eigen::Vector3d::Zero();
  unsigned width=0, height=0;
  bool valid() const { return !matrix.empty(); }
};

struct SensorData {
  cv::Mat image;  // CV_8UC3，BGR，独立拥有像素内存
  TimePoint timestamp{};
  Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();
  double bullet_speed = 0;  // m/s
};

// 第三讲输出：一块装甲板的图像观测。
struct Armor {
  std::array<cv::Point2f, 4> corners{};  // 左上、右上、右下、左下
  bool large_armor = false;
  int class_id = -1;
  double confidence = 0;
};

// 第四讲输出：当前观测时刻的单目标状态。无目标用 std::nullopt 表示。
struct Target {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // m，IMU稳定系中相对云台原点的目标向量
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // m/s，同一坐标系
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // m/s^2，同一坐标系

  // --- 整车状态（第四讲旋转靶输出，第五讲按转速二选一）---
  // 单装甲板线性模型无法表达"车体绕中心旋转 + 换板"，旋转靶时第四讲
  // 输出整车状态；第五讲看到 has_vehicle 且 |omega| 足够大时改用整车预测：
  //   预测时刻板朝向 yaw_pred = yaw + omega * t_total；
  //   选命中时刻最正对枪口的那块板 i*；
  //   p_armor = center + center_velocity * t_total + radius * u(yaw_pred + i* * 2π/N)。
  bool has_vehicle = false;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // 车心位置，m，同一坐标系
  Eigen::Vector3d center_velocity = Eigen::Vector3d::Zero();  // 车心速度，m/s
  double yaw = 0.0;      // 车体 yaw（rad，槽位 0 的参考角，世界系水平面）
  double omega = 0.0;    // 车体 yaw 角速度，rad/s（绕世界系 z 轴）
  double radius = 0.0;   // 装甲板到车心的水平半径，m
  int plate_count = 4;   // 装甲板数（哨兵/步兵均为 4 块，90° 间隔）
};

// 第五讲输出：绝对角使用 rad，IO 边界统一转换单位和方向。
struct Command {
  bool control = false;
  bool shoot = false;
  double yaw = 0;
  double pitch = 0;
};
}  // namespace training
