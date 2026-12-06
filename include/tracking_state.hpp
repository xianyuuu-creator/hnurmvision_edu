#pragma once

#include "model_selector.hpp"
#include "plate_geometry.hpp"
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
// 两个互相独立、互不写入的预测模型：
//   1. CA 单板卡尔曼滤波：状态 x = [位置(3), 速度(3), 加速度(3)]，
//      负责静止/平移目标（两帧初始化、丢失判定、马氏关联门控）。
//   2. RM 整车统一相位模型（rotation::Model）：圆心/半径/统一相位/ω/α
//      联合估计，负责旋转目标（槽位关联在模型内部）。
// 模型选择器（model_selector::Selector）按整车 |ω| + 迟滞决定输出走
// 哪个分支；接管平滑由第五讲的 takeover::Blender（λ 迟滞）承担。
// 其余为可视化状态（250 ms 预测框、预测误差、PnP 位姿轴）。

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

  // --- 整车统一相位模型（旋转靶 RM）；独立于单板 CA，不随 reset() 清空 ---
  rotation::Model rotation;
  // RotationModel 换靶/重置代际（跟踪 rotation.generation()，变化即清空
  // 随物理板身份绑定的安装几何）。
  int rotation_generation = -1;
  // 整车模型生命周期（诊断/日志用；状态由模型本身导出）：
  //   INITIALIZING   ：模型未收敛（valid=false），预测不可信；
  //   TRACKING       ：模型有效且最近被接受样本 < kCoastEnterS；
  //   COASTING       ：模型有效但短时无新接受样本（漏检/遮挡/背面），
  //                    继续输出全板预测，开火由 aim_sigma 置信门控；
  //   REINITIALIZING ：持续失配触发重锚（rotation::Model 内部判定，
  //                    记录原因后回到 INITIALIZING）。
  enum class RmLifecycle {
    INITIALIZING,
    TRACKING,
    COASTING,
    REINITIALIZING,
  };
  RmLifecycle rm_lifecycle = RmLifecycle::INITIALIZING;
  int last_reanchor_count = -1;  // 重锚事件日志基准（诊断）
  // 整车模型驱动的每板安装几何（车体坐标系角点，随物理板身份持久）。
  plate_geom::Model plate_geom;

  // --- 模型选择器（按整车角速度 + 迟滞选择 CA/RM 分支）---
  // 只决定输出走哪条分支，不修改任何滤波器状态。
  model_selector::Selector model_selector;
  // 上一帧选择器是否处于 RM（RM→CA 边沿检测）：切出 RM 时 lesson04 清除
  // 仅属于 RM 的预测状态（相位/ω/α/窗口/板几何/车辆中心 KF），并把 CA
  // 卡尔曼重置为用当前观测重新两帧初始化（旧 RM 轨迹位置不得作 CA 初始
  // 状态）。不随 reset() 清空（边沿语义跨 CA 重置保持）。
  bool was_rm_mode = false;

  // --- 250 ms 预测可视化 ---
  // 预测时间 n（秒）。默认 0.25 s = 250 ms；可以在 main/config 里改成变量。
  double prediction_horizon = 0.25;
  bool has_prediction = false;
  std::array<cv::Point2f, 4> predicted_corners{};
  // 预测板中心（整车模式为板中心三维角点投影的板心；画面标注用）。
  bool has_predicted_center = false;
  cv::Point2f predicted_center{};
  bool has_prediction_error = false;
  double last_prediction_error = 0.0;  // m，预测位置与 250 ms 后测量位置的差

  // --- 整车模式三板并行预测（每次整车状态更新后同时预测全部板）---
  // 每块物理板在预测时刻的投影轮廓 + 物理身份（槽位）+ 可见性（三维
  // 几何判定：正反面/车体遮挡）；身份 = 槽位，跨帧/换板/丢检不变。
  struct PlatePrediction {
    bool has = false;      // 本帧投影成功（4 角点全部在相机前方）
    int slot = -1;         // 物理板身份（槽位）
    std::array<cv::Point2f, 4> corners{};
    bool has_center = false;
    cv::Point2f center{};
    plate_geom::Visibility visibility = plate_geom::Visibility::INVALID;
  };
  std::array<PlatePrediction, 8> plate_predictions{};
  // 统一预测时刻（上一帧旋转靶弹道解的命中时刻与板槽位，由 main 从
  // Command 写入）：预测框与该命中时刻对齐，与弹道/开火同一时刻口径。
  double rm_aim_lead_s = 0.0;
  int rm_aim_slot = -1;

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
    rm_lifecycle = RmLifecycle::INITIALIZING;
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
    has_predicted_center = false;
    predicted_center = cv::Point2f(0.0f, 0.0f);
    plate_predictions.fill(PlatePrediction{});
    rm_aim_lead_s = 0.0;
    rm_aim_slot = -1;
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
