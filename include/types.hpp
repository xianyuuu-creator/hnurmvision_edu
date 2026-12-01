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
  // 第八轮诊断：与图像时刻匹配的云台自身角度（接口约定，rad，与命令同参考系），
  // 用于指令层与执行层的对比（事件触发日志的第 8 层）。
  double gimbal_yaw_rad = 0;
  double gimbal_pitch_rad = 0;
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

  // 本帧输出是否来自"新观测"（CA 选中观测更新 / 整车关联更新），
  // 而非丢失后的外推保持。恢复状态机只把新观测对应的指向记作搜索锚点，
  // 防止被污染的预测结果覆盖可信锚点。
  bool fresh_observation = false;

  // --- 整车状态（第四讲旋转靶输出，第五讲按转速二选一）---
  // 单装甲板线性模型无法表达"车体绕中心旋转 + 换板"，旋转靶时第四讲
  // 输出整车状态；第五讲看到 has_vehicle 且 |omega| 足够大时改用整车预测：
  //   预测时刻板朝向 yaw_pred = yaw + omega * t_total；
  //   选命中时刻最正对枪口的那块板 i*；
  //   p_armor = center + center_velocity * t_total + radius * u(yaw_pred + i* * 2π/N)。
  bool has_vehicle = false;
  // 旋转几何模型（RotationModel）的有效性与拟合残差：第六轮融合接管的证据输入。
  bool rm_valid = false;
  double rm_residual = 0.0;  // m
  // 第十轮：统一车辆相位模型的接管证据与不确定度（射击门控用）。
  // rm_predict_ok：模型此刻仍可做有界预测（valid + 不确定度决定的有效期）。
  bool rm_predict_ok = false;
  double rm_alpha = 0.0;         // rad/s²，统一相位角加速度
  double rm_omega_sigma = 0.0;   // rad/s，σ_ω
  double rm_theta_sigma = 0.0;   // rad，σ_θ（参考时刻）
  double rm_center_sigma = 0.0;  // m，σ_C（单轴）
  double rm_radius_sigma = 0.0;  // m，σ_R
  // 整车信任状态机当前状态（诊断用；0=CA_ONLY 1=CANDIDATE 2=ACTIVE）。
  int vehicle_trust = 0;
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
