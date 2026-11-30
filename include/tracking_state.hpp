#pragma once

#include "types.hpp"

#include <array>
#include <chrono>
#include <deque>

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
struct VehicleFilter {
  // 状态 x = [cx, cy, cz, vcx, vcy, vcz, r, theta, omega]^T
  //   c     : 车心位置（世界系，x 前 / y 左 / z 上）
  //   vc    : 车心速度
  //   r     : 装甲板到车心的水平半径
  //   theta : 车体 yaw（槽位 0 的参考角，不换行不缠绕，可连续增长）
  //   omega : 车体 yaw 角速度（绕世界系 z 轴）
  // 测量 z = [p_x, p_y, p_z, theta_plate]：板位置 + 板外法线的水平朝向角。
  using StateVector = Eigen::Matrix<double, 9, 1>;
  using StateCovariance = Eigen::Matrix<double, 9, 9>;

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

  void reset() {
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
