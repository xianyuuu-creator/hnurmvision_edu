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
  TimePoint timestamp{};  // 图像采集时刻（steady 口径，由 ROS 戳减去消息年龄对齐）
  std::int64_t ros_image_stamp_ns = 0;  // 图像头 ROS 系统时间戳（ns，诊断用）
  Eigen::Quaterniond imu_q = Eigen::Quaterniond::Identity();
  double bullet_speed = 0;  // m/s
  // 与图像时刻匹配的云台自身角度（rad，与命令同参考系）。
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

// 每块物理装甲板的安装几何（车体坐标系 4 角点，随物理板身份 i 维护）。
// 车体坐标系：原点 = 旋转中心 C，x 轴 = 统一车辆相位 0 方向（随车体旋
// 转）；p_world(t) = C + R(θ(t))·p_vehicle。角点顺序与检测一致
// （左上/右上/右下/左下，面向板外侧看）。has[i]=false 时使用默认矩形
// 先验（hit_solver::Input.plate_half_width/height）。由 plate_geom::Model
// 多帧鲁棒估计维护，预测框/命中检查共用同一套角点。
struct PlateGeometrySet {
  bool has[8] = {};
  Eigen::Vector3d corners[8][4] = {};
};

// 第四讲输出：当前观测时刻的单目标状态。无目标用 std::nullopt 表示。
struct Target {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // m，IMU稳定系中相对云台原点的目标向量
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // m/s，同一坐标系
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  // m/s^2，同一坐标系

  // 本帧输出是否来自新观测（而非丢失后的外推保持）；恢复状态机只把
  // 新观测对应的指向记作搜索锚点。
  bool fresh_observation = false;

  // --- 整车状态（旋转靶输出，第五讲按模型选择使用）---
  // 板 i 位置 = center + center_velocity·t + radius·u(yaw + ω·t + i·2π/N)。
  bool has_vehicle = false;
  // 旋转几何模型的有效性与拟合残差（接管证据输入）。
  bool rm_valid = false;
  double rm_residual = 0.0;  // m
  // 统一车辆相位模型的接管证据与不确定度（射击门控用）。
  // rm_predict_ok：模型此刻仍可做有界预测。
  bool rm_predict_ok = false;
  double rm_alpha = 0.0;         // rad/s²，统一相位角加速度
  double rm_omega_sigma = 0.0;   // rad/s，σ_ω
  double rm_theta_sigma = 0.0;   // rad，σ_θ（参考时刻）
  double rm_center_sigma = 0.0;  // m，σ_C（单轴）
  double rm_radius_sigma = 0.0;  // m，σ_R
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // 车心位置，m，同一坐标系
  Eigen::Vector3d center_velocity = Eigen::Vector3d::Zero();  // 车心速度，m/s（平移-旋转解耦：来自独立车辆中心 KF，不再恒为 0）
  double yaw = 0.0;      // 统一车辆相位（rad，槽位 0 的参考角，世界系水平面）
  double omega = 0.0;    // 车体 yaw 角速度，rad/s（绕世界系 z 轴）
  double radius = 0.0;   // 装甲板到车心的水平半径，m
  int plate_count = 4;   // 装甲板数（4 块，90° 间隔）
  // 每块物理板的高度偏移（m，相对车心 z；随物理板身份 i 维护，位置预测/
  // 弹道交点/命中区域共用同一套三维几何）。
  double plate_z_offset[4] = {};
  // 每块物理板的安装几何（车体坐标系角点；has=false 用默认矩形先验）。
  // 由第四讲 plate_geom::Model 多帧估计，预测框与命中检查共用。
  PlateGeometrySet plate_geom;
};

// 第五讲输出：绝对角使用 rad，IO 边界统一转换单位和方向。
struct Command {
  bool control = false;
  bool shoot = false;
  double yaw = 0;
  double pitch = 0;
  // 旋转靶开火诊断（与 /tf 装甲板真值比对预测误差用）。
  bool has_hit_prediction = false;
  Eigen::Vector3d hit_point_prediction = Eigen::Vector3d::Zero();  // 世界系命中点（相对云台原点）
  double hit_due_s = 0.0;  // 从图像时刻到命中时刻的秒数（t_hit 口径）
  int hit_slot = -1;       // 预测命中的物理板槽位
  // 旋转靶统一预测时刻（画面预测框用）：RM 接管时每帧带出命中时刻与
  // 目标板槽位，画面预测与该时刻对齐（弹道解与预测框同一命中时刻）。
  bool has_rm_aim = false;
  double rm_aim_lead_s = 0.0;  // 命中时刻 lead（图像时刻口径）
  int rm_aim_slot = -1;        // 本帧弹道解的物理板槽位
};
}  // namespace training
