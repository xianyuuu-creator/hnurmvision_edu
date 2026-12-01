#pragma once

#include "model_selector.hpp"
#include "rotation_model.hpp"
#include "types.hpp"

#include <array>
#include <chrono>
#include <deque>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace training {
// 第四讲的跨帧状态。
//
// 三部分：
//   1. 单板卡尔曼滤波（CA）：状态 x = [位置(3), 速度(3), 加速度(3)]；
//   2. 两帧初始化与丢失判定；
//   3. 可视化（250 ms 预测框、预测误差）。
//
// 旋转靶维护独立的整车滤波器（VehicleFilter，与 CA 互不写入）：状态
// x = [车心(3), 车心速度(3), θ, ω]，测量 = 板位置 + 板外法线角；换板只
// 改变槽位。半径 r 不进状态（固定 kVehicleRadius = 0.21 m——含 r 的 9 维
// 版本会滑进"车心追着板跑、r→0"的退化解，位置/朝向创新为 0 无法自纠）。
// 可信度状态机（CA_ONLY/CANDIDATE/ACTIVE）在 vehicle_assoc.hpp。
enum class VehicleTrust {
  CA_ONLY = 0,
  CANDIDATE = 1,
  ACTIVE = 2,
};

// 跨帧关联用的观测快照（世界系位置 + 法线角，rad）。
struct VehicleAssocObs {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

struct VehicleFilter {
  // 状态 x = [cx, cy, cz, vcx, vcy, vcz, theta, omega]^T（世界系，x 前 /
  // y 左 / z 上）；theta 为槽位 0 参考角（连续展开）；半径固定 0.21 m。
  // 测量 z = [p_x, p_y, p_z, theta_plate]：板位置 + 板外法线水平朝向角。
  using StateVector = Eigen::Matrix<double, 8, 1>;
  using StateCovariance = Eigen::Matrix<double, 8, 8>;

  bool initialized = false;
  TimePoint last_update{};  // 上一次成功测量更新的时刻
  StateVector x = StateVector::Zero();
  StateCovariance P = StateCovariance::Identity();
  int updates = 0;          // 初始化后的成功更新次数（收敛判定用）
  int rejections = 0;       // 连续被拒观测数，超限后重新初始化

  // omega 初始化的前一帧缓存：同一块板的两帧朝向差 / dt。
  bool has_last_obs = false;
  double last_obs_yaw = 0.0;
  TimePoint last_obs_time{};

  // 最近一次成功更新的板位置（世界系），用于无观测帧的输出。
  Eigen::Vector3d last_plate = Eigen::Vector3d::Zero();

  // --- 跨帧同板关联与可信度状态机（逻辑在 vehicle_assoc.hpp）---
  // trust: 只有 ACTIVE 才允许整车模型接管输出。
  VehicleTrust trust = VehicleTrust::CA_ONLY;
  int consecutive_consistent = 0;  // 连续"角度变化与模型 ω·dt 一致"的关联数
  int linked_updates = 0;          // 被接受的证据总数（EKF 接受或 RM 接受）
  TimePoint last_link_time{};      // 最近一次成功关联的时刻（失联超时用）

  // 上一帧观测快照（位置+法线），供跨帧同板关联使用。
  std::vector<VehicleAssocObs> prev_frame_obs;
  TimePoint prev_frame_time{};
  bool has_prev_frame = false;

  // 统一车辆相位模型（圆心/半径/ω 联合估计，吃本帧全部观测）。
  rotation::Model rotation;

  // 装甲板数 N：车辆模型配置，rotation/输出共用。
  int plate_count = 4;

  void reset() {
    // 只重初始化同板 EKF（账本清理）；可信度证据与统一车辆相位模型
    // 不随 EKF 重置清空（接管层由 RM 驱动，换靶由 RM 门限处理）。
    initialized = false;
    last_update = TimePoint{};
    x.setZero();
    P.setIdentity();
    updates = 0;
    rejections = 0;
    has_last_obs = false;
    last_obs_yaw = 0.0;
    last_obs_time = TimePoint{};
    last_plate.setZero();
  }
};

struct TrackingState {
  // Kalman 状态：[px, py, pz, vx, vy, vz, ax, ay, az]^T，世界系（x 前、y 左、z 上）。
  using StateVector = Eigen::Matrix<double, 9, 1>;
  using StateCovariance = Eigen::Matrix<double, 9, 9>;

  // --- 卡尔曼滤波 ---
  bool initialized = false;
  TimePoint last_update{};  // 上一次测量更新的图像时刻
  StateVector x = StateVector::Zero();
  StateCovariance P = StateCovariance::Identity();

  // --- 第一帧 -> 第二帧的初始化 ---
  bool has_previous = false;
  Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
  TimePoint previous_time{};

  // --- 丢失判定 ---
  bool has_last_seen = false;
  TimePoint last_seen{};

  // --- 整车滤波器（旋转靶）；独立于单板 CA，不随 reset() 清空 ---
  VehicleFilter vehicle;

  // --- 模型选择器（按整车角速度 + 迟滞选择 CA/RM 分支）---
  // 只决定输出走哪条分支，不修改任何滤波器状态。
  model_selector::Selector model_selector;

  // --- 250 ms 预测可视化 ---
  // 预测时间 n（秒）。默认 0.25 s = 250 ms；可以在 main/config 里改成变量。
  double prediction_horizon = 0.25;
  bool has_prediction = false;
  std::array<cv::Point2f, 4> predicted_corners{};
  bool has_prediction_error = false;
  double last_prediction_error = 0.0;  // m，预测位置与 250 ms 后测量位置的差

  // --- 录屏/答辩用的 PnP 自检数据 ---
  bool has_reprojection_error = false;
  double last_reprojection_error = 0.0;  // px

  // --- PnP 位姿可视化：原点 + 三个局部轴端点，像素 ---
  bool has_pose = false;
  std::array<cv::Point2f, 4> pose_axes{};

  struct PendingPrediction {
    TimePoint due{};                          // 这条预测应该在哪个时刻被检验
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  // 世界系预测位置
  };
  std::deque<PendingPrediction> pending_predictions;

  void reset() {
    initialized = false;
    last_update = TimePoint{};
    x.setZero();
    P.setIdentity();

    has_previous = false;
    previous_position.setZero();
    previous_time = TimePoint{};

    has_last_seen = false;
    last_seen = TimePoint{};

    has_prediction = false;
    predicted_corners.fill(cv::Point2f(0.0f, 0.0f));
    has_prediction_error = false;
    last_prediction_error = 0.0;
    has_reprojection_error = false;
    last_reprojection_error = 0.0;
    has_pose = false;
    pose_axes.fill(cv::Point2f(0.0f, 0.0f));
    pending_predictions.clear();
  }
};
}  // namespace training
