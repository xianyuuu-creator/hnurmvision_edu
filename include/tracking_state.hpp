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
// 仅第四讲使用；由学员设计跨帧状态，其余讲不接收它。
//
// 状态分三块：
//   1. 卡尔曼滤波：匀加速模型，状态 x = [位置(3), 速度(3), 加速度(3)]，世界系；
//   2. 两帧初始化：第一帧只记录，第二帧用位置差算出初始速度，加速度从 0 开始；
//   3. 可视化：250 ms 预测框、预测误差。main.cpp 只读这些字段画图。
//
// 旋转靶另外维护一个整车滤波器（VehicleFilter）：单装甲板 CA 无法表达
// "车体绕中心旋转 + 换板"，整车滤波把观测（板位置 + 板朝向角）解释成
// 车心平移 + 绕竖直轴旋转，换板只改变槽位、不打断状态。
//
// 半径 r 不作为状态估计：E004 实测 9 维（含 r）版本会滑进"车心追着板跑、
// r 收敛到 ~0.017 m"的退化解——该解的位置/朝向创新都是 0，滤波器无法自纠。
// r 是已知设备参数（D004 测量 0.21 m），直接固定成常量 kVehicleRadius，
// 状态降为 8 维后模型良态，位置门控才真正有效。
// 整车可信度状态机（第一轮算法修改）。
// CA_ONLY:        整车滤波只积累证据，瞄准输出永远走单板 CA；
// VEHICLE_CANDIDATE: 证据达到第一档（连续一致关联更新），继续积累，仍不接管；
// VEHICLE_ACTIVE: 证据达到第二档才接管；证据退化/失联/滤波重置即回退。
// 转移条件与迟滞全部实现在 include/vehicle_assoc.hpp::update_trust。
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
  // 状态 x = [cx, cy, cz, vcx, vcy, vcz, theta, omega]^T
  //   c     : 车心位置（世界系，x 前 / y 左 / z 上）
  //   vc    : 车心速度
  //   theta : 车体 yaw（槽位 0 的参考角，不换行不缠绕，可连续增长）
  //   omega : 车体 yaw 角速度（绕世界系 z 轴）
  // 半径固定 kVehicleRadius = 0.21 m，不进状态。
  // 测量 z = [p_x, p_y, p_z, theta_plate]：板位置 + 板外法线的水平朝向角。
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

  // --- 第一轮算法修改：跨帧同板关联与可信度状态机 ---
  // 状态转移逻辑在 include/vehicle_assoc.hpp；这里只存证据与快照。
  // trust: 只有 ACTIVE 才允许整车模型接管瞄准输出；CANDIDATE 只积累证据。
  VehicleTrust trust = VehicleTrust::CA_ONLY;
  int consecutive_consistent = 0;  // 连续"角度变化与模型 ω·dt 一致"的关联更新数
  int linked_updates = 0;          // 通过跨帧关联且被 EKF 接受的更新总数（每帧≤1）
  TimePoint last_link_time{};      // 最近一次成功关联的时刻（失联超时用）

  // 上一帧原始观测快照（位置+法线），供跨帧同板关联使用；诊断用副本在 DiagLog 内。
  std::vector<VehicleAssocObs> prev_frame_obs;
  TimePoint prev_frame_time{};
  bool has_prev_frame = false;

  // 第三轮：旋转几何估计（滑动窗口 LS 圆心/半径/ω），与 EKF 吃同一条关联观测；
  // 输出接管时用它的圆心与半径覆盖固定 0.21 假设（EKF 仍负责相位/角速度平滑）。
  // 第十轮：重构为统一车辆相位模型，吃本帧全部观测（槽位关联在模型内部完成）。
  rotation::Model rotation;

  // 装甲板数 N：车辆模型配置（lesson04 的 kPlateCount），rotation/输出共用，
  // 不在多个文件中重复硬编码。
  int plate_count = 4;

  void reset() {
    // 第十轮：本函数只重初始化"同板 EKF"（换靶/发散后的账本清理）。
    // 可信度证据（trust/linked_updates/last_link_time）与统一车辆相位模型
    // （rotation）**不**随 EKF 重置清空——接管层由 RM 的 predict_ok 与几何
    // 门驱动，EKF 发散（实测 ω 发散到 5.77 rad/s 后位置硬门全拒）不应
    // 周期性抹掉旋转模型的证据窗口；换靶由 RM 自身的拟合门/时界处理。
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

  // --- 整车滤波器（旋转靶）；独立于上面的单板 CA，不随 reset() 清空 ---
  VehicleFilter vehicle;

  // --- 第十二轮：模型选择器（按整车角速度 + 迟滞选择 CA/RM 预测分支）---
  // 只决定本帧输出走哪条分支；CA 与整车模型的状态各自独立维护，
  // 选择器不修改任何滤波器状态。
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
