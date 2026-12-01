#include "lessons.hpp"
#include "vehicle_assoc.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace training {
namespace {

// 装甲板四角在现实中的尺寸（m）。标准小装甲标称 135x55 mm；但第三讲输出的
// 四边形取的是两条灯条的外侧长边，仿真器实际几何测得约 140x60 mm。
// 用 140x60 时重投影误差约 0.05 px，且与 TF 真值的距离一致。
constexpr double kArmorWidth = 0.140;
constexpr double kArmorHeight = 0.060;

constexpr double kMaxDt = 0.5;               // s，超过就认为跟踪断掉
constexpr double kLostTimeout = 0.2;         // s，无观测超过它彻底重置
constexpr double kReprojectionLimit = 2.5;   // px，坏 PnP 会到 3.5px
constexpr double kMaxTargetRange = 15.0;     // m，明显跑飞的结果直接丢弃
constexpr double kAssociationGate = 0.15;    // m，欧氏粗门控，防换板/坏观测
// 第七轮：CA 两帧初始化的速度物理上界（= lesson05 的 kMaxTrackSpeed 同值，
// 训练靶峰值速度 0.79 m/s × 1.5 安全系数）。仅用于拒绝跨物体配对，不是 Q/R。
constexpr double kCaInitMaxSpeed = 1.2;      // m/s
constexpr double kMahalanobisGate = 11.34;   // 3 自由度卡方 99%，硬门控

// 卡尔曼参数。CA 模型：过程噪声由“加加速度”刻画，R 由 PnP 位置噪声刻画。
constexpr double kProcessJerkVariance = 0.2;           // m^2/s^5
constexpr double kMeasurementVariance = 0.008 * 0.008; // m^2，PnP 位置噪声约 2~8 mm
constexpr double kInitialPositionVariance = 0.10 * 0.10;  // m^2
constexpr double kInitialVelocityVariance = 1.0 * 1.0;    // (m/s)^2
constexpr double kInitialAccelerationVariance = 3.0 * 3.0;  // (m/s^2)^2

// --- 整车滤波器参数（旋转靶）---
constexpr int kPlateCount = 4;                        // 哨兵/步兵 4 块板，90° 间隔
// 板到车心的水平半径是已知设备参数（D004 实测 0.21 m），直接固定。
// E004 曾把 r 放进状态一起估：r 弱可观测（"车心贴在板上 + r→0"的解同样
// 满足所有测量），滤波器滑进去后马氏门反而把正确观测拒掉，r 死锁在
// 0.017 m 附近、车心跟着板摆 ±0.7 m。固定 r 后该退化消失。
constexpr double kVehicleRadius = 0.21;               // m，训练哨兵装甲半径（D004 测量）
constexpr double kVehicleYawMeasSigma = 0.03;         // rad，PnP 板朝向噪声约 1.7°
constexpr double kVehicleYawMeasVariance =
    kVehicleYawMeasSigma * kVehicleYawMeasSigma;
constexpr double kVehicleSlotGate = 0.7;              // rad，槽位匹配最大角误差
constexpr double kVehicleMahalanobisGate = 13.3;      // 卡方(4, 99%)，硬门控
// 第五轮：位置硬门（固定几何门，不受 P 膨胀影响）。
// 依据：真板同帧模型错配 ≤ r·ω·dt ≈ 1.4cm + 车心漂移 + 3σ_pos ≈ 2.4cm，
// 0.15m 有 4 倍以上裕量；能量机关灯条等假目标（实测位置偏差 0.5~0.9m）
// 被确定性排除，不再经由 P 膨胀的马氏门漏进滤波器。
constexpr double kVehiclePosGate = 0.15;              // m
// 第十三轮：kVehicleInitYawDelta（固定 0.5 rad）废弃——dt 感知门见
// vehicle_observe 初始化路径（|Δyaw| ≤ ω_max·dt + 3σ_yaw，且 dt ≥ 0.02 s）。
constexpr double kVehicleMaxRejections = 15;          // 连续拒观测超限 → 重新初始化
// 原 kVehicleActiveOmega / kVehicleActiveUpdates / kVehicleActiveOmegaVar
// 已迁移到 include/vehicle_assoc.hpp（数值不变），由可信度状态机使用。
// 整车接管后的最长断观测时间。E004 原为 0.2 s（和单板 CA 共用），旋转靶
// 斜视角度下检测断续，0.2 s 一断就整帧无输出、占空比掉到 ~60%。整车模型
// 是常角速度外推（θ+ω·t 精确），撑到 1 s 仍可靠，占空比不再被检测空窗吃掉。
constexpr double kVehicleHoldTimeout = 1.0;           // s，无观测仍持续输出的上限
constexpr double kVehicleCenterPosNoise = 1e-4;       // m^2/s，车心位置过程噪声密度
constexpr double kVehicleCenterVelNoise = 0.05;       // (m/s)^2/s，车心速度过程噪声密度
constexpr double kVehicleThetaNoise = 1e-6;           // rad^2/s，theta 过程噪声密度
constexpr double kVehicleOmegaNoise = 1e-3;           // (rad/s)^2/s，omega 过程噪声密度

constexpr bool kDebugPrint = true;

// 第七轮诊断：CA 两帧初始化被速度上界门拒绝的累计次数（跨物体配对计数）。
int ca_init_rejections_ = 0;

// 讲义的云台系（x 前、y 左、z 上） -> 仿真器模型系（+x 右、+y 上、-z 前）。
// 每一列 = 讲义的一个轴在模型系里的方向。
const Eigen::Matrix3d& gimbal_to_model() {
  static const Eigen::Matrix3d matrix = (Eigen::Matrix3d() <<
      0.0, -1.0, 0.0,
      0.0, 0.0, 1.0,
      -1.0, 0.0, 0.0).finished();
  return matrix;
}

// 仿真器 map 系（+x 指向靶车、+y 向上、+z 观察者右侧） -> 讲义世界系。
// 每一列 = map 的一个轴在世界系里的方向。
const Eigen::Matrix3d& map_to_world() {
  static const Eigen::Matrix3d matrix = (Eigen::Matrix3d() <<
      1.0, 0.0, 0.0,
      0.0, 0.0, -1.0,
      0.0, 1.0, 0.0).finished();
  return matrix;
}

const std::vector<cv::Point3f>& armor_object_points() {
  static const std::vector<cv::Point3f> points = {
      {-kArmorWidth / 2.0f, -kArmorHeight / 2.0f, 0.0f},  // 左上
      {kArmorWidth / 2.0f, -kArmorHeight / 2.0f, 0.0f},   // 右上
      {kArmorWidth / 2.0f, kArmorHeight / 2.0f, 0.0f},    // 右下
      {-kArmorWidth / 2.0f, kArmorHeight / 2.0f, 0.0f},   // 左下
  };
  return points;
}

double seconds_between(TimePoint newer, TimePoint older) {
  return std::chrono::duration<double>(newer - older).count();
}

Eigen::Vector3d to_eigen(const cv::Vec3d& value) {
  return Eigen::Vector3d(value[0], value[1], value[2]);
}

double polygon_area(const std::array<cv::Point2f, 4>& corners) {
  double twice_area = 0.0;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const cv::Point2f& a = corners[i];
    const cv::Point2f& b = corners[(i + 1) % corners.size()];
    twice_area += static_cast<double>(a.x) * b.y -
                  static_cast<double>(b.x) * a.y;
  }
  return std::abs(twice_area) * 0.5;
}

struct Observation {
  cv::Vec3d rvec{};                  // 装甲板相对相机的姿态
  cv::Vec3d tvec{};                  // 装甲板中心，相机光学系，m
  Eigen::Vector3d p_gimbal = Eigen::Vector3d::Zero();
  Eigen::Vector3d p_world = Eigen::Vector3d::Zero();
  std::array<cv::Point2f, 4> corners{};
  double reprojection_error = 0.0;   // px
  double area = 0.0;                 // px^2，用于第一帧选最大目标
  double world_yaw = 0.0;            // 板外法线的水平朝向角，rad，指向相机一侧
};

// PnP + 相机 -> 云台 -> 模型 -> map -> 世界系。返回 nullopt 表示这块板不可用。
std::optional<Observation> observe_armor(const Armor& armor,
                                         const Eigen::Quaterniond& q,
                                         const CameraCalibration& calibration) {
  const std::vector<cv::Point3f>& object_points = armor_object_points();
  const std::vector<cv::Point2f> image_points(armor.corners.begin(),
                                              armor.corners.end());

  cv::Mat rvec;
  cv::Mat tvec;
  bool ok = cv::solvePnP(object_points, image_points, calibration.matrix,
                         calibration.distortion, rvec, tvec, false,
                         cv::SOLVEPNP_IPPE);
  if (!ok || tvec.empty() || !std::isfinite(tvec.at<double>(2)) ||
      tvec.at<double>(2) <= 0.0) {
    ok = cv::solvePnP(object_points, image_points, calibration.matrix,
                      calibration.distortion, rvec, tvec, false,
                      cv::SOLVEPNP_ITERATIVE);
  }
  if (!ok || tvec.empty()) return std::nullopt;

  const Eigen::Vector3d p_cam(tvec.at<double>(0), tvec.at<double>(1),
                              tvec.at<double>(2));
  if (!p_cam.allFinite()) return std::nullopt;

  // 重投影误差：把四个物体点投回图像，和检测角点比较。平面 PnP 必须检查它。
  std::vector<cv::Point2f> reprojected;
  cv::projectPoints(object_points, rvec, tvec, calibration.matrix,
                    calibration.distortion, reprojected);
  if (reprojected.size() != image_points.size()) return std::nullopt;
  double sum_error = 0.0;
  for (std::size_t i = 0; i < image_points.size(); ++i) {
    sum_error += cv::norm(reprojected[i] - image_points[i]);
  }
  const double reprojection_error =
      sum_error / static_cast<double>(image_points.size());
  if (!std::isfinite(reprojection_error) ||
      reprojection_error > kReprojectionLimit) {
    return std::nullopt;
  }

  Observation observation;
  observation.rvec = cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1),
                               rvec.at<double>(2));
  observation.tvec = cv::Vec3d(p_cam.x(), p_cam.y(), p_cam.z());
  observation.corners = armor.corners;
  observation.reprojection_error = reprojection_error;
  observation.area = polygon_area(armor.corners);

  // p_gimbal = R_camera2gimbal * p_cam + t_camera2gimbal
  observation.p_gimbal =
      calibration.camera_to_gimbal * p_cam +
      calibration.camera_to_gimbal_translation;

  // 讲义云台系 -> 仿真器模型系 -> imu_q -> 仿真器 map -> 讲义世界系
  const Eigen::Vector3d p_model = gimbal_to_model() * observation.p_gimbal;
  const Eigen::Vector3d p_map = q * p_model;
  observation.p_world = map_to_world() * p_map;

  if (!observation.p_world.allFinite()) return std::nullopt;
  const double range = observation.p_world.norm();
  if (range < 0.3 || range > kMaxTargetRange) return std::nullopt;

  // 板外法线的水平朝向角（世界系），整车滤波器用它区分"哪块板"。
  // PnP 物体系 +z 是板法线；可见板的外法线必然指向相机一侧，否则取反。
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  Eigen::Vector3d normal_camera(rotation.at<double>(0, 2),
                                rotation.at<double>(1, 2),
                                rotation.at<double>(2, 2));
  if (normal_camera.dot(-p_cam) < 0.0) normal_camera = -normal_camera;
  const Eigen::Vector3d normal_gimbal =
      calibration.camera_to_gimbal * normal_camera;
  const Eigen::Vector3d normal_model = gimbal_to_model() * normal_gimbal;
  const Eigen::Vector3d normal_map = q * normal_model;
  const Eigen::Vector3d normal_world = map_to_world() * normal_map;
  observation.world_yaw = std::atan2(normal_world.y(), normal_world.x());

  return observation;
}

// 世界系 -> 相机光学系，用于把 250 ms 后的预测位置投影成像素。
Eigen::Vector3d world_to_camera(const Eigen::Vector3d& p_world,
                                const Eigen::Quaterniond& q,
                                const CameraCalibration& calibration) {
  const Eigen::Vector3d p_map = map_to_world().transpose() * p_world;
  const Eigen::Vector3d p_model = q.conjugate() * p_map;
  const Eigen::Vector3d p_gimbal = gimbal_to_model().transpose() * p_model;
  return calibration.camera_to_gimbal.transpose() *
         (p_gimbal - calibration.camera_to_gimbal_translation);
}

cv::Point2f project_camera_point(const Eigen::Vector3d& p_cam,
                                 const CameraCalibration& calibration) {
  std::vector<cv::Point3f> points = {
      {static_cast<float>(p_cam.x()), static_cast<float>(p_cam.y()),
       static_cast<float>(p_cam.z())}};
  std::vector<cv::Point2f> projected;
  cv::projectPoints(points, cv::Vec3d(0.0, 0.0, 0.0),
                    cv::Vec3d(0.0, 0.0, 0.0), calibration.matrix,
                    calibration.distortion, projected);
  if (projected.empty()) return cv::Point2f(0.0f, 0.0f);
  return projected.front();
}

// 位姿可视化用的物体点：原点 + 三个 7 cm 轴端点。
const std::vector<cv::Point3f>& pose_axis_object_points() {
  static const std::vector<cv::Point3f> points = {
      {0.0f, 0.0f, 0.0f},
      {0.07f, 0.0f, 0.0f},
      {0.0f, 0.07f, 0.0f},
      {0.0f, 0.0f, 0.07f},
  };
  return points;
}

std::array<cv::Point2f, 4> project_pose_axes(
    const cv::Vec3d& rvec, const cv::Vec3d& tvec,
    const CameraCalibration& calibration) {
  std::vector<cv::Point2f> projected;
  cv::projectPoints(pose_axis_object_points(), rvec, tvec,
                    calibration.matrix, calibration.distortion, projected);
  std::array<cv::Point2f, 4> axes{};
  if (projected.size() == axes.size()) {
    std::copy(projected.begin(), projected.end(), axes.begin());
  }
  return axes;
}

Eigen::Matrix<double, 9, 9> transition_matrix(double dt) {
  Eigen::Matrix<double, 9, 9> f = Eigen::Matrix<double, 9, 9>::Identity();
  const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
  f.block<3, 3>(0, 3) = dt * i;
  f.block<3, 3>(0, 6) = 0.5 * dt * dt * i;
  f.block<3, 3>(3, 6) = dt * i;
  return f;
}

Eigen::Matrix<double, 9, 9> process_noise(double dt) {
  Eigen::Matrix<double, 9, 9> q = Eigen::Matrix<double, 9, 9>::Zero();
  const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt3 * dt;
  const double dt5 = dt4 * dt;
  q.block<3, 3>(0, 0) = kProcessJerkVariance * (dt5 / 20.0) * i;
  q.block<3, 3>(0, 3) = kProcessJerkVariance * (dt4 / 8.0) * i;
  q.block<3, 3>(0, 6) = kProcessJerkVariance * (dt3 / 6.0) * i;
  q.block<3, 3>(3, 0) = q.block<3, 3>(0, 3);
  q.block<3, 3>(3, 3) = kProcessJerkVariance * (dt3 / 3.0) * i;
  q.block<3, 3>(3, 6) = kProcessJerkVariance * (dt2 / 2.0) * i;
  q.block<3, 3>(6, 0) = q.block<3, 3>(0, 6);
  q.block<3, 3>(6, 3) = q.block<3, 3>(3, 6);
  q.block<3, 3>(6, 6) = kProcessJerkVariance * dt * i;
  return q;
}

void kalman_predict(TrackingState& state, double dt) {
  const Eigen::Matrix<double, 9, 9> f = transition_matrix(dt);
  state.x = f * state.x;
  state.P = f * state.P * f.transpose() + process_noise(dt);
}

void kalman_update(TrackingState& state, const Eigen::Vector3d& position) {
  Eigen::Matrix<double, 3, 9> h = Eigen::Matrix<double, 3, 9>::Zero();
  h.block<3, 3>(0, 0).setIdentity();

  const Eigen::Matrix3d r =
      kMeasurementVariance * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d s = h * state.P * h.transpose() + r;
  const Eigen::Matrix<double, 9, 3> k =
      state.P * h.transpose() * s.inverse();

  const Eigen::Vector3d innovation = position - h * state.x;
  state.x += k * innovation;
  state.P = (Eigen::Matrix<double, 9, 9>::Identity() - k * h) * state.P;
}

void initialize_filter(TrackingState& state, const Eigen::Vector3d& position,
                       const Eigen::Vector3d& velocity, TimePoint timestamp) {
  state.initialized = true;
  state.x.head<3>() = position;
  state.x.segment<3>(3) = velocity;
  state.x.segment<3>(6).setZero();
  state.P.setZero();
  state.P.topLeftCorner<3, 3>() =
      kInitialPositionVariance * Eigen::Matrix3d::Identity();
  state.P.block<3, 3>(3, 3) =
      kInitialVelocityVariance * Eigen::Matrix3d::Identity();
  state.P.block<3, 3>(6, 6) =
      kInitialAccelerationVariance * Eigen::Matrix3d::Identity();
  state.last_update = timestamp;
}

// ---------------- 整车滤波器（旋转靶） ----------------
//
// 模型（tup 式，见 docs/lesson05_auto_aim_open_source_analysis.md §6.4）：
//   板 i 的世界位置  p_i = c + r * u(theta + i * 2π/N)，u(φ) = (cos φ, sin φ, 0)
//   板 i 的朝向角    θ_i = theta + i * 2π/N（外法线水平方向）
// 测量 z = [p_x, p_y, p_z, θ_plate]，θ_plate 由 PnP rvec + imu_q 给出。
// 换板只改变槽位 i，状态 theta/omega/车心连续，不需要重置。
double wrap_pi(double angle) { return std::remainder(angle, 2.0 * kPi); }

// 板朝向角在水平面的单位向量（板外法线方向，也即车心指向板的方向）。
Eigen::Vector3d plate_direction(double phi) {
  return Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0);
}

Eigen::Matrix<double, 8, 8> vehicle_transition(double dt) {
  Eigen::Matrix<double, 8, 8> f = Eigen::Matrix<double, 8, 8>::Identity();
  f.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  f(6, 7) = dt;  // theta += omega * dt
  return f;
}

Eigen::Matrix<double, 8, 8> vehicle_process_noise(double dt) {
  Eigen::Matrix<double, 8, 8> q = Eigen::Matrix<double, 8, 8>::Zero();
  q(0, 0) = q(1, 1) = q(2, 2) = kVehicleCenterPosNoise * dt;
  q(3, 3) = q(4, 4) = q(5, 5) = kVehicleCenterVelNoise * dt;
  q(6, 6) = kVehicleThetaNoise * dt;
  q(7, 7) = kVehicleOmegaNoise * dt;
  return q;
}

void vehicle_predict(VehicleFilter& vehicle, double dt) {
  const Eigen::Matrix<double, 8, 8> f = vehicle_transition(dt);
  vehicle.x = f * vehicle.x;
  vehicle.P = f * vehicle.P * f.transpose() + vehicle_process_noise(dt);
}

// ---------------- 阶段0 观测诊断结构（纯记录，不参与滤波/控制） ----------------
// 每条进入整车滤波器的观测一份，字段全部是"发生了什么"，不包含任何判断结论。
// 单位约定：角度 rad、长度 m、时间 s。
struct VehicleObsDiag {
  // 观测流（由 DiagLog 填写，跨帧/同帧统一按到达顺序）
  double dt_obs_s = 0;         // 距上一条已记录观测的时间（s，未 clamp）
  double dtheta_obs_rad = 0;   // wrap(本观测θ_obs − 上一条观测θ_obs)（rad）

  // 观测量
  double p_x_m = 0, p_y_m = 0, p_z_m = 0;  // 板位置（世界系）
  double theta_obs_rad = 0;                // 板外法线水平朝向角

  // 处理阶段：0=缓存首帧 1=dt无效重置缓存 2=同板判定失败重置缓存
  //           3=两帧初始化成功 4=已初始化后的更新尝试
  int phase = 0;

  // 滤波状态（预测后、更新前）
  double dt_predict_s = 0;       // 预测步使用的 dt（已 clamp）
  double theta_pred_rad = 0;
  double omega_pred_rads = 0;    // rad/s
  double omega_dt_pred_rad = 0;  // omega * dt_predict（模型预期旋转角）

  // 槽位匹配与更新结果
  int slot = 0;
  double residual_yaw_rad = 0;   // wrap(θ_obs − φ)
  double d2 = -1;                // 马氏距离平方；未计算=-1
  double pos_innov_m = 0;        // 位置创新范数（m）
  bool accepted = false;
  int reject_reason = 0;  // 0=接受 1=槽位门 2=S逆非有限 3=d2非有限 4=马氏门 5=位置硬门

  // 更新后
  double theta_after_rad = 0;
  double omega_after_rads = 0;
  int updates_after = 0;
  int rejections_after = 0;
};

// 槽位匹配 + EKF 更新。返回 false 表示该观测被拒（换板噪声/坏 PnP/发散）。
bool vehicle_update(VehicleFilter& vehicle, const Observation& observation,
                    TimePoint timestamp, VehicleObsDiag* diag) {
  const double theta = vehicle.x(6);
  // 离观测朝向最近的槽位：i* = round(wrap(θ_obs - θ) * N / 2π)
  const int slot = static_cast<int>(std::lround(
      wrap_pi(observation.world_yaw - theta) * kPlateCount / (2.0 * kPi)));
  const double phi = theta + slot * 2.0 * kPi / kPlateCount;
  const double residual_yaw = wrap_pi(observation.world_yaw - phi);
  if (diag) {
    diag->slot = slot;
    diag->residual_yaw_rad = residual_yaw;
  }
  if (std::abs(residual_yaw) > kVehicleSlotGate) {
    if (diag) diag->reject_reason = 1;
    return false;
  }

  const Eigen::Vector3d u = plate_direction(phi);
  const Eigen::Vector3d u_prime(-std::sin(phi), std::cos(phi), 0.0);
  const Eigen::Vector3d predicted =
      vehicle.x.head<3>() + kVehicleRadius * u;

  // 测量雅可比：h = [c + r*u(φ); φ]，r 是固定常量不进状态。
  Eigen::Matrix<double, 4, 8> h = Eigen::Matrix<double, 4, 8>::Zero();
  h.block<3, 3>(0, 0).setIdentity();
  h.block<3, 1>(0, 6) = kVehicleRadius * u_prime;
  h(3, 6) = 1.0;

  Eigen::Matrix4d r = Eigen::Matrix4d::Zero();
  r(0, 0) = r(1, 1) = r(2, 2) = kMeasurementVariance;
  r(3, 3) = kVehicleYawMeasVariance;

  const Eigen::Matrix4d s = h * vehicle.P * h.transpose() + r;
  const Eigen::Matrix4d s_inv = s.inverse();
  if (!s_inv.allFinite()) {
    if (diag) diag->reject_reason = 2;
    return false;
  }

  Eigen::Vector4d innovation;
  innovation.head<3>() = observation.p_world - predicted;
  innovation(3) = residual_yaw;
  if (diag) diag->pos_innov_m = innovation.head<3>().norm();

  // 位置硬门（第五轮）：固定几何门，与协方差无关。
  if (innovation.head<3>().norm() > kVehiclePosGate) {
    if (diag) diag->reject_reason = 5;
    return false;
  }

  // 马氏硬门控：挡住换板瞬间的坏 PnP（边缘朝向的板朝向/位置都不可靠）。
  const double d2 = innovation.transpose() * s_inv * innovation;
  if (diag) diag->d2 = d2;
  if (!std::isfinite(d2)) {
    if (diag) diag->reject_reason = 3;
    return false;
  }
  if (d2 > kVehicleMahalanobisGate) {
    if (diag) diag->reject_reason = 4;
    return false;
  }

  const Eigen::Matrix<double, 8, 4> k =
      vehicle.P * h.transpose() * s_inv;
  vehicle.x += k * innovation;
  vehicle.P =
      (Eigen::Matrix<double, 8, 8>::Identity() - k * h) * vehicle.P;
  ++vehicle.updates;
  vehicle.rejections = 0;
  vehicle.last_update = timestamp;
  vehicle.last_plate = observation.p_world;
  if (diag) diag->accepted = true;
  return true;
}

// 每个观测都喂给整车滤波器：先预测到当前时刻，再槽位匹配 + 更新。
// diag 只用于阶段0诊断记录；传入 nullptr 时行为与无诊断版本完全一致。
void vehicle_observe(VehicleFilter& vehicle, const Observation& observation,
                     TimePoint timestamp, VehicleObsDiag* diag) {
  if (diag) {
    diag->p_x_m = observation.p_world.x();
    diag->p_y_m = observation.p_world.y();
    diag->p_z_m = observation.p_world.z();
    diag->theta_obs_rad = observation.world_yaw;
  }
  if (vehicle.initialized) {
    const double dt = std::clamp(
        seconds_between(timestamp, vehicle.last_update), 0.0,
        kVehicleHoldTimeout);
    if (dt > 0.0) vehicle_predict(vehicle, dt);
    if (diag) {
      diag->phase = 4;
      diag->dt_predict_s = dt;
      diag->theta_pred_rad = vehicle.x(6);
      diag->omega_pred_rads = vehicle.x(7);
      diag->omega_dt_pred_rad = vehicle.x(7) * dt;
    }
    if (!vehicle_update(vehicle, observation, timestamp, diag)) {
      ++vehicle.rejections;
      // 换靶后旧状态永远对不上新目标：连续拒观测超限就重新初始化。
      if (vehicle.rejections > kVehicleMaxRejections) vehicle.reset();
    }
    if (diag) {
      diag->theta_after_rad = vehicle.x(6);
      diag->omega_after_rads = vehicle.x(7);
      diag->updates_after = vehicle.updates;
      diag->rejections_after = vehicle.rejections;
    }
    return;
  }

  // 初始化：同一块板的两帧 → omega ≈ Δθ/Δt，车心 = p - r0*u(θ)。
  if (!vehicle.has_last_obs) {
    if (diag) diag->phase = 0;
    vehicle.has_last_obs = true;
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  const double dt = seconds_between(timestamp, vehicle.last_obs_time);
  if (diag) diag->dt_predict_s = dt;
  if (!(dt > 0.0) || dt > kMaxDt) {
    if (diag) diag->phase = 1;
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  // 第十三轮：初始化两帧判据改为 dt 感知。固定 0.5 rad 门在相邻帧
  // （dt≈0.036 s）允许 13.9 rad/s 的假转速通过（假检测对把 EKF ω 初始化
  // 成发散值，实机实测 5.77 rad/s）；同帧双板 dt≈0 还会产生 0/0 的 NaN
  // ω0。改用与跨帧关联门同形：|Δyaw| ≤ ω_max·dt + 3σ_yaw，并要求最小
  // 时间间隔；ω0 再按 ω_max 物理上限截断。
  constexpr double kMinInitDt = 0.02;  // s，同帧/近帧观测不初始化
  const double init_yaw_tol =
      vehicle_assoc::kMaxExpectedOmega * dt + 3.0 * kVehicleYawMeasSigma;
  if (dt < kMinInitDt) {
    if (diag) diag->phase = 2;
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  if (std::abs(wrap_pi(observation.world_yaw - vehicle.last_obs_yaw)) >
      init_yaw_tol) {
    // 两帧之间换了板：把当前观测当作新的第一帧，等下一帧同板再初始化。
    if (diag) diag->phase = 2;
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  const double omega0_raw =
      wrap_pi(observation.world_yaw - vehicle.last_obs_yaw) / dt;
  const double omega0 = std::clamp(omega0_raw, -vehicle_assoc::kMaxExpectedOmega,
                                   vehicle_assoc::kMaxExpectedOmega);
  const double theta0 = observation.world_yaw;
  const Eigen::Vector3d u0 = plate_direction(theta0);
  vehicle.x << observation.p_world - kVehicleRadius * u0, 0.0, 0.0, 0.0,
      theta0, omega0;
  vehicle.P.setZero();
  vehicle.P(0, 0) = vehicle.P(1, 1) = vehicle.P(2, 2) = 0.3 * 0.3;
  vehicle.P(3, 3) = vehicle.P(4, 4) = vehicle.P(5, 5) = 1.0 * 1.0;
  vehicle.P(6, 6) = 0.05 * 0.05;
  vehicle.P(7, 7) = 0.5 * 0.5;
  vehicle.initialized = true;
  vehicle.updates = 0;
  vehicle.rejections = 0;
  vehicle.last_update = timestamp;
  vehicle.last_plate = observation.p_world;
  vehicle.has_last_obs = false;
  if (diag) {
    diag->phase = 3;
    diag->theta_after_rad = theta0;
    diag->omega_after_rads = omega0;
    diag->updates_after = 0;
    diag->rejections_after = 0;
  }
}

// 整车模型是否允许接管输出：由可信度状态机（vehicle_assoc.hpp）决定，
// 只有 VEHICLE_ACTIVE 才输出；CANDIDATE 仅积累证据。失联宽限已由状态机
// 的 1.0 s 超时回退覆盖，这里不再重复判定。
std::optional<Target> vehicle_target(const VehicleFilter& vehicle,
                                     TimePoint timestamp) {
  if (vehicle.trust != VehicleTrust::ACTIVE) return std::nullopt;
  const double dt_hold = std::clamp(
      seconds_between(timestamp, vehicle.last_update), 0.0,
      kVehicleHoldTimeout);
  const Eigen::Vector3d center = vehicle.x.head<3>() +
                                 vehicle.x.segment<3>(3) * dt_hold;
  const double theta = vehicle.x(6) + vehicle.x(7) * dt_hold;
  Target target;
  target.has_vehicle = true;
  // position 只作第五讲的初始猜测（迭代里会被整车预测覆盖）；
  // velocity/acceleration 用整车中心量，避免触发尖峰门控。
  target.position = center + kVehicleRadius * plate_direction(theta);
  target.velocity = vehicle.x.segment<3>(3);
  target.acceleration.setZero();
  target.center = center;
  target.center_velocity = vehicle.x.segment<3>(3);
  target.yaw = theta;
  target.omega = vehicle.x(7);
  target.radius = kVehicleRadius;
  target.plate_count = vehicle.plate_count;
  // 第三/五/十轮：旋转几何估计（统一车辆相位模型，纯位置驱动 + 槽位
  // 归一化 + 加权鲁棒回归）**可做有界预测**时，用其圆心/半径/角速度/相位
  // 整体覆盖 EKF 值——位置角回归的 ω 不受法线斜视角偏差影响（实测法线
  // 角速率偏低 22%）；统一相位跨换板连续，参考集合 {θ+k·2π/N} 与 EKF 一致，
  // 可直接替换。predict_ok 含"不确定度决定的外推有效期"，有效期一过即
  // 停止使用旧相位（不再追逐过期预测）。
  if (vehicle.rotation.predict_ok(timestamp)) {
    // 第十一轮：圆心外推与相位预测使用同一时间基准——圆心的参考时刻是
    // 最近可靠样本时刻（rotation.ref_time()），外推到图像时刻 timestamp；
    // 相位 theta_at(timestamp) 同样以图像时刻为基准，命中解算再统一
    // 叠加 latency + t_flight（不重复）。
    const double dt_rm =
        seconds_between(timestamp, vehicle.rotation.ref_time());
    target.center = vehicle.rotation.center() +
                    vehicle.x.segment<3>(3) * dt_rm;
    target.radius = vehicle.rotation.radius();
    target.yaw = vehicle.rotation.theta_at(timestamp);
    target.omega = vehicle.rotation.omega();
  }
  target.plate_count = vehicle.plate_count;
  target.rm_valid = vehicle.rotation.valid();
  target.rm_residual = vehicle.rotation.residual_rms();
  target.rm_predict_ok = vehicle.rotation.predict_ok(timestamp);
  target.rm_alpha = vehicle.rotation.alpha();
  target.rm_omega_sigma = vehicle.rotation.omega_sigma();
  target.rm_theta_sigma = vehicle.rotation.theta_sigma();
  target.rm_center_sigma = vehicle.rotation.center_sigma();
  target.rm_radius_sigma = vehicle.rotation.radius_sigma();
  target.vehicle_trust = static_cast<int>(vehicle.trust);
  return target;
}

// 整车模式的预测框：预测"命中时刻最正对枪口的那块板"的世界位置，
// 投影成像素后把当前观测板的四角平移过去（和单板 CA 的框同一画法）。
// 单板 CA 的预测框在换板时是垃圾（外推的板已经转走），整车模型能
// 直接算出一块真实的板在 horizon 后的位置，所以整车模式也要画框。
// 第十轮：直接用 vehicle_target 输出的统一车辆状态（RM 相位/圆心/半径
// 或 EKF 回退值），保证画面与瞄准用的是同一套状态。
void draw_vehicle_prediction(TrackingState& state, const Target& vt,
                             const Observation& observation,
                             const Eigen::Quaterniond& q,
                             const CameraCalibration& calibration) {
  state.has_prediction = false;
  double horizon = state.prediction_horizon;
  if (!std::isfinite(horizon) || horizon <= 0.0) horizon = 0.25;

  const Eigen::Vector3d center = vt.center;
  const double theta_now = vt.yaw;
  const double theta_pred = theta_now + vt.omega * horizon;
  const Eigen::Vector3d center_pred =
      center + vt.center_velocity * horizon;

  // 预测时刻最正对枪口（云台原点，近似）的那块板。
  const double phi_shoot = std::atan2(-center_pred.y(), -center_pred.x());
  const int slot = static_cast<int>(std::lround(
      wrap_pi(phi_shoot - theta_pred) * vt.plate_count / (2.0 * kPi)));
  const double phi_plate = theta_pred + slot * 2.0 * kPi / vt.plate_count;
  const Eigen::Vector3d predicted_position =
      center_pred + vt.radius * plate_direction(phi_plate);

  if (!predicted_position.allFinite()) return;
  const Eigen::Vector3d predicted_camera =
      world_to_camera(predicted_position, q, calibration);
  const cv::Point2f current_pixel =
      project_camera_point(to_eigen(observation.tvec), calibration);
  if (predicted_camera.z() > 0.05) {
    const cv::Point2f predicted_pixel =
        project_camera_point(predicted_camera, calibration);
    const cv::Point2f shift = predicted_pixel - current_pixel;
    if (std::isfinite(shift.x) && std::isfinite(shift.y)) {
      for (std::size_t i = 0; i < observation.corners.size(); ++i) {
        state.predicted_corners[i] = observation.corners[i] + shift;
      }
      state.has_prediction = true;
    }
  }
}

// 数据关联：有历史就选“离预测位置最近”的候选，第一帧选面积最大的。
std::optional<Observation> choose_observation(
    const std::vector<Observation>& observations, const TrackingState& state,
    double prediction_dt) {
  if (observations.empty()) return std::nullopt;

  Eigen::Vector3d reference = Eigen::Vector3d::Zero();
  bool has_reference = false;
  if (state.initialized) {
    reference = state.x.head<3>() + state.x.segment<3>(3) * prediction_dt +
                0.5 * state.x.segment<3>(6) * prediction_dt * prediction_dt;
    has_reference = true;
  } else if (state.has_previous) {
    reference = state.previous_position;
    has_reference = true;
  }

  if (!has_reference) {
    return *std::max_element(
        observations.begin(), observations.end(),
        [](const Observation& a, const Observation& b) {
          return a.area < b.area;
        });
  }

  // 还没初始化：只有两帧位置，用欧氏最近邻 + 粗门控。
  if (!state.initialized) {
    const auto best = std::min_element(
        observations.begin(), observations.end(),
        [&reference](const Observation& a, const Observation& b) {
          return (a.p_world - reference).squaredNorm() <
                 (b.p_world - reference).squaredNorm();
        });
    if (best == observations.end()) return std::nullopt;
    if ((best->p_world - reference).norm() > kAssociationGate) {
      return std::nullopt;
    }
    return *best;
  }

  // 已初始化：用预测协方差做马氏距离硬门控。
  // 参考河北科技大学学报的对比：马氏硬门控 ID 正确率 99.65%，
  // 明显高于最近邻 89.70%；这里不需要 JPDA。
  const Eigen::Matrix<double, 9, 9> f = transition_matrix(prediction_dt);
  const Eigen::Matrix<double, 9, 9> p_pred =
      f * state.P * f.transpose() + process_noise(prediction_dt);
  const Eigen::Matrix3d s =
      p_pred.topLeftCorner<3, 3>() +
      kMeasurementVariance * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d s_inv = s.inverse();
  if (!s_inv.allFinite()) return std::nullopt;

  const Observation* best = nullptr;
  double best_d2 = kMahalanobisGate;
  for (const Observation& observation : observations) {
    const Eigen::Vector3d innovation = observation.p_world - reference;
    if (innovation.norm() > kAssociationGate) continue;  // 欧氏粗门控
    const double d2 = innovation.transpose() * s_inv * innovation;
    if (!std::isfinite(d2)) continue;
    if (d2 <= best_d2) {
      best_d2 = d2;
      best = &observation;
    }
  }
  if (best == nullptr) return std::nullopt;
  return *best;
}

// 没有可用观测时的统一处理：预测框和误差立即失效，超时则重置滤波器。
void mark_missed(TrackingState& state, TimePoint timestamp) {
  state.has_prediction = false;
  state.has_prediction_error = false;
  state.has_reprojection_error = false;
  state.has_pose = false;
  state.pending_predictions.clear();
  if (state.has_last_seen &&
      seconds_between(timestamp, state.last_seen) > kLostTimeout) {
    state.reset();
  }
}

// 短暂丢检（单帧/几帧）时不立刻断输出：把滤波器状态外推到当前时刻继续
// 输出目标。第五讲的连续帧门控不会被打断，FIRE 占空比因此提高；
// 超过 kLostTimeout 后 mark_missed 已重置滤波器，这里返回 nullopt。
std::optional<Target> hold_target(TrackingState& state, TimePoint timestamp) {
  if (!state.initialized || !state.has_last_seen) return std::nullopt;
  if (seconds_between(timestamp, state.last_seen) > kLostTimeout) {
    return std::nullopt;
  }
  const double dt =
      std::clamp(seconds_between(timestamp, state.last_update), 0.0, kMaxDt);
  if (dt > 0.0) kalman_predict(state, dt);
  state.last_update = timestamp;
  Target target;
  target.position = state.x.head<3>();
  target.velocity = state.x.segment<3>(3);
  target.acceleration = state.x.segment<3>(6);
  return target;
}

void print_debug(const std::vector<Armor>& armors,
                 const std::vector<Observation>& observations,
                 const Observation& selected, const Target& target,
                 double prediction_error, bool has_prediction_error) {
  static int counter = 0;
  if (++counter % 30 != 0) return;

  std::cout << std::fixed << std::setprecision(3)
            << "[lesson04] armors=" << armors.size()
            << " obs=" << observations.size()
            << " reproj=" << selected.reprojection_error << "px"
            << " tvec=(" << selected.tvec[0] << ", " << selected.tvec[1]
            << ", " << selected.tvec[2] << ")"
            << " p_world=(" << target.position.x() << ", "
            << target.position.y() << ", " << target.position.z() << ")"
            << " v=(" << target.velocity.x() << ", " << target.velocity.y()
            << ", " << target.velocity.z() << ")"
            << " a=(" << target.acceleration.x() << ", "
            << target.acceleration.y() << ", " << target.acceleration.z()
            << ")"
            << " init_rej=" << ca_init_rejections_;
  if (has_prediction_error) {
    std::cout << " pred_err=" << prediction_error << "m";
  }
  std::cout << " corners=";
  for (const auto& corner : selected.corners) {
    std::cout << "(" << corner.x << "," << corner.y << ")";
  }
  std::cout << '\n';
}

void print_vehicle_debug(const VehicleFilter& vehicle,
                         const TrackingState& state) {
  static int counter = 0;
  if (++counter % 30 != 0) return;
  std::cout << std::fixed << std::setprecision(3)
            << "[lesson04-vehicle] center=(" << vehicle.x(0) << ", "
            << vehicle.x(1) << ", " << vehicle.x(2) << ")"
            << " vc=(" << vehicle.x(3) << ", " << vehicle.x(4) << ", "
            << vehicle.x(5) << ")"
            << " theta=" << vehicle.x(6) * 180.0 / kPi << "deg"
            << " omega=" << vehicle.x(7) << "rad/s"
            << " omega_sigma=" << std::sqrt(vehicle.P(7, 7)) << "rad/s"
            << " trust=" << static_cast<int>(vehicle.trust)
            << " consistent=" << vehicle.consecutive_consistent
            << " updates=" << vehicle.updates
            << " rot=" << (vehicle.rotation.valid() ? 1 : 0)
            << " rot_fail=" << vehicle.rotation.fail_reason()
            << (vehicle.rotation.valid()
                    ? " rot_c=(" + std::to_string(vehicle.rotation.center().x()) +
                          ", " + std::to_string(vehicle.rotation.center().y()) +
                          ", " + std::to_string(vehicle.rotation.center().z()) +
                          ")" +
                          " rot_r=" + std::to_string(vehicle.rotation.radius()) +
                          " rot_omega=" + std::to_string(vehicle.rotation.omega())
                    : " rot_none")
            << " last_plate=(" << vehicle.last_plate.x() << ", "
            << vehicle.last_plate.y() << ", " << vehicle.last_plate.z() << ")";
  if (state.has_prediction) {
    cv::Point2f box_center(0.0f, 0.0f);
    for (const auto& corner : state.predicted_corners) {
      box_center += corner;
    }
    box_center *= 1.0f / static_cast<float>(state.predicted_corners.size());
    std::cout << " pred_box=(" << box_center.x << ", " << box_center.y << ")";
  } else {
    std::cout << " pred_box=none";
  }
  std::cout << '\n';
}

// ---------------- 阶段0 诊断日志器 ----------------
// 只记录、不参与任何滤波/控制/输出选择。三个 CSV 文件：
//   frame.csv  帧级：每帧一行（帧序、时刻、观测数、更新数、整车状态与激活标志）
//   obs.csv    观测级：每条进入整车滤波器的观测一行（按原有顺序，含槽位/残差/拒绝原因）
//   pairs.csv  跨帧配对候选：上一帧观测 × 当前帧观测 的原始差异统计（纯诊断，未验证）
// 单位约定：角度 rad、长度 m、时间 s（字段名带后缀标注）。
// 帧行由"下一次 begin_frame"写出（带上一帧结束时累计的更新/拒绝计数）；
// 最后一次的帧行在析构时补写。文件每 300 帧 flush 一次，退出时关闭。
class DiagLog {
 public:
  DiagLog() { open(); }
  ~DiagLog() { write_pending_frame(); frame_.close(); obs_.close(); pairs_.close(); }

  // 必须在车辆观测循环之前调用；pairing 使用上一帧与本帧的观测快照。
  void begin_frame(TimePoint timestamp, std::size_t n_armors,
                   const std::vector<Observation>& observations,
                   const TrackingState& state) {
    if (!first_t_.has_value()) first_t_ = timestamp;
    const double t_s = seconds_between(timestamp, *first_t_);

    // 1) 补写上一帧行（计数属于上一帧，状态快照是上一帧结束时的值）。
    write_pending_frame();

    // 2) 跨帧配对候选（上一帧观测 × 当前帧观测）。
    if (has_prev_frame_) {
      const double dt_pair_s = t_s - prev_t_s_;
      const double vc_disp_m =
          state.vehicle.x.segment<3>(3).norm() * dt_pair_s;
      for (std::size_t i = 0; i < prev_obs_.size(); ++i) {
        for (std::size_t j = 0; j < observations.size(); ++j) {
          const double dyaw_rad =
              wrap_pi(observations[j].world_yaw - prev_obs_[i].yaw);
          const double dx = observations[j].p_world.x() - prev_obs_[i].x;
          const double dy = observations[j].p_world.y() - prev_obs_[i].y;
          const double dz = observations[j].p_world.z() - prev_obs_[i].z;
          const double dist_m = std::sqrt(dx * dx + dy * dy + dz * dz);
          // 暂定宽界候选标记（仅诊断，未验证；不参与任何滤波/门控/控制）。
          const int same_plate = (dist_m < 0.5 && std::abs(dyaw_rad) < 0.785) ? 1 : 0;
          const int adjacent = (dist_m < 0.5 && std::abs(dyaw_rad) >= 0.785 &&
                                std::abs(dyaw_rad) < 2.356) ? 1 : 0;
          pairs_ << frame_seq_ << ',' << i << ',' << j << ','
                 << fmt(dt_pair_s) << ',' << fmt(dyaw_rad) << ','
                 << fmt(dist_m) << ',' << fmt(vc_disp_m) << ','
                 << same_plate << ',' << adjacent << '\n';
        }
      }
    }

    // 3) 保存当前帧观测快照（供下一帧配对）。
    prev_obs_.clear();
    for (const Observation& o : observations) {
      prev_obs_.push_back({o.p_world.x(), o.p_world.y(), o.p_world.z(),
                           o.world_yaw});
    }
    prev_t_s_ = t_s;
    has_prev_frame_ = true;

    // 4) 记录本帧元数据（帧行由下一次 begin_frame/析构时写出）。
    pending_seq_ = frame_seq_;
    pending_t_s_ = t_s;
    pending_n_armors_ = static_cast<long>(n_armors);
    pending_n_obs_ = static_cast<long>(observations.size());
    snap(state);
    cur_n_fed_ = 0;
    cur_n_ok_ = 0;
    cur_n_rej_ = 0;
    obs_seq_ = 0;
    ++frame_seq_;
    if (frame_seq_ % 300 == 0) {
      frame_.flush();
      obs_.flush();
      pairs_.flush();
    }
  }

  // 每条实际进入整车 EKF 的观测在 vehicle_observe 返回后调用一次
  // （第一轮修改后每帧最多一条；link 为跨帧关联结果）。
  void obs_row(VehicleObsDiag& d, TimePoint timestamp,
               const vehicle_assoc::AssocResult& link) {
    ++cur_n_fed_;
    if (d.accepted) {
      ++cur_n_ok_;
    } else if (d.reject_reason != 0 || d.phase == 2) {
      ++cur_n_rej_;
    }
    const double t_s = seconds_between(timestamp, *first_t_);
    if (has_last_obs_) {
      d.dt_obs_s = t_s - last_obs_t_s_;
      d.dtheta_obs_rad = wrap_pi(d.theta_obs_rad - last_obs_theta_);
    }
    last_obs_t_s_ = t_s;
    last_obs_theta_ = d.theta_obs_rad;
    has_last_obs_ = true;

    // 观测流角变化与模型预期之差（用观测流 dt 计算；同帧 dt≈0 的行由分析侧过滤）。
    const double resid_obs_vs_pred_rad =
        wrap_pi(d.dtheta_obs_rad - d.omega_pred_rads * d.dt_obs_s);

    obs_ << frame_seq_ - 1 << ',' << obs_seq_++ << ',' << d.phase << ','
         << fmt(d.p_x_m) << ',' << fmt(d.p_y_m) << ',' << fmt(d.p_z_m) << ','
         << fmt(d.theta_obs_rad) << ',' << fmt(d.dt_predict_s) << ','
         << fmt(d.dt_obs_s) << ',' << fmt(d.dtheta_obs_rad) << ','
         << fmt(d.theta_pred_rad) << ',' << fmt(d.omega_pred_rads) << ','
         << fmt(d.omega_dt_pred_rad) << ',' << d.slot << ','
         << fmt(d.residual_yaw_rad) << ',' << fmt(d.d2) << ','
         << fmt(d.pos_innov_m) << ',' << (d.accepted ? 1 : 0) << ','
         << d.reject_reason << ',' << fmt(resid_obs_vs_pred_rad) << ','
         << fmt(d.theta_after_rad) << ',' << fmt(d.omega_after_rads) << ','
         << d.updates_after << ',' << d.rejections_after << ','
         << (link.has_link ? 1 : 0) << ',' << fmt(link.dt_s) << ','
         << fmt(link.dyaw_rad) << ',' << fmt(link.dist_m) << ','
         << link.prev_idx << '\n';
  }

 private:
  void open() {
    const auto run_id = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const std::string dir = "/tmp/hnurm_diag/run_" + std::to_string(run_id);
    std::filesystem::create_directories(dir);
    std::cout << "[diag] logging to " << dir << "\n";
    frame_.open(dir + "/frame.csv");
    obs_.open(dir + "/obs.csv");
    pairs_.open(dir + "/pairs.csv");
    frame_ << "frame_seq,t_s,n_armors,n_obs,n_obs_to_ekf,n_updates_ok,"
              "n_rejects,vehicle_initialized,theta_rad,omega_rads,"
              "omega_sigma_rads,vehicle_trust,vehicle_active,"
              "updates_total,rejections_total\n";
    obs_ << "frame_seq,obs_seq,phase,p_x_m,p_y_m,p_z_m,theta_obs_rad,"
            "dt_predict_s,dt_obs_s,dtheta_obs_rad,theta_pred_rad,"
            "omega_pred_rads,omega_dt_pred_rad,slot,residual_yaw_rad,d2,"
            "pos_innov_m,accepted,reject_reason,resid_obs_vs_pred_rad,"
            "theta_after_rad,omega_after_rads,updates_after,rejections_after,"
            "linked,link_dt_s,link_dyaw_rad,link_dist_m,link_prev_obs_seq\n";
    pairs_ << "frame_seq,prev_obs_seq,cur_obs_seq,dt_pair_s,dyaw_rad,dist_m,"
              "vc_disp_m,same_plate_cand,adjacent_slot_cand\n";
    frame_ << std::fixed << std::setprecision(6);
    obs_ << std::fixed << std::setprecision(6);
    pairs_ << std::fixed << std::setprecision(6);
  }

  void snap(const TrackingState& state) {
    snap_initialized_ = state.vehicle.initialized;
    snap_theta_ = state.vehicle.x(6);
    snap_omega_ = state.vehicle.x(7);
    snap_omega_sigma_ = std::sqrt(state.vehicle.P(7, 7));
    snap_trust_ = static_cast<int>(state.vehicle.trust);
    snap_active_ = state.vehicle.trust == VehicleTrust::ACTIVE;
    snap_updates_ = state.vehicle.updates;
    snap_rejections_ = state.vehicle.rejections;
  }

  void write_pending_frame() {
    if (pending_seq_ < 0) return;
    frame_ << pending_seq_ << ',' << fmt(pending_t_s_) << ','
           << pending_n_armors_ << ',' << pending_n_obs_ << ','
           << cur_n_fed_ << ',' << cur_n_ok_ << ',' << cur_n_rej_ << ','
           << (snap_initialized_ ? 1 : 0) << ',' << fmt(snap_theta_) << ','
           << fmt(snap_omega_) << ',' << fmt(snap_omega_sigma_) << ','
           << snap_trust_ << ',' << (snap_active_ ? 1 : 0) << ','
           << snap_updates_ << ',' << snap_rejections_ << '\n';
    pending_seq_ = -1;
  }

  static std::string fmt(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.6f", v);
    return buf;
  }

  std::ofstream frame_, obs_, pairs_;
  std::optional<TimePoint> first_t_;

  // 帧行暂存：由下一次 begin_frame 或析构写出。
  long pending_seq_ = -1;
  double pending_t_s_ = 0;
  long pending_n_armors_ = 0;
  long pending_n_obs_ = 0;
  bool snap_initialized_ = false;
  double snap_theta_ = 0, snap_omega_ = 0, snap_omega_sigma_ = 0;
  int snap_trust_ = 0;
  bool snap_active_ = false;
  int snap_updates_ = 0, snap_rejections_ = 0;

  // 本帧累计。
  long cur_n_fed_ = 0;
  long cur_n_ok_ = 0;
  long cur_n_rej_ = 0;
  long frame_seq_ = 0;
  long obs_seq_ = 0;

  // 跨帧配对：上一帧观测快照 {x,y,z,yaw}。
  struct PrevObs {
    double x, y, z, yaw;
  };
  std::vector<PrevObs> prev_obs_;
  double prev_t_s_ = 0;
  bool has_prev_frame_ = false;

  // 观测流（obs.csv 的 dt_obs/dtheta_obs）。
  bool has_last_obs_ = false;
  double last_obs_t_s_ = 0;
  double last_obs_theta_ = 0;
};

DiagLog& diag_log() {
  static DiagLog log;
  return log;
}

}  // namespace

// 第四讲：位姿、坐标与基础跟踪
//
// 输入格式：
//   armors     : const std::vector<Armor>&，第三讲输出的本帧装甲板观测。
//   timestamp  : TimePoint，本帧图像时刻；只能与其他 TimePoint 求时间差。
//   imu_q      : const Eigen::Quaterniond&，图像时刻的归一化姿态四元数。
//   calibration: const CameraCalibration&：
//                matrix=3x3 CV_64F 相机内参；distortion=1x5 CV_64F 畸变；
//                camera_to_gimbal=相机到云台的 3x3 旋转矩阵；
//                camera_to_gimbal_translation=相机到云台平移，单位 m。
//   state      : TrackingState&，仅本讲使用的跨帧状态；函数需要原地更新。
// 输出格式：
//   std::optional<Target>。有目标时：
//   - position : IMU 稳定参考系中、相对云台原点的目标向量，单位 m；
//   - velocity : 同一参考坐标系中的目标速度，单位 m/s。
//   本课程统一使用 x 向前、y 向左、z 向上的右手坐标系。
//   无有效观测、PnP 失败或跟踪未建立时返回 std::nullopt。
std::optional<Target> lesson04_tracking(
    const std::vector<Armor>& armors, TimePoint timestamp,
    const Eigen::Quaterniond& imu_q, const CameraCalibration& calibration,
    TrackingState& state) {
  if (!calibration.valid()) {
    mark_missed(state, timestamp);
    return std::nullopt;
  }

  Eigen::Quaterniond q = imu_q;
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
    mark_missed(state, timestamp);
    return std::nullopt;
  }
  q.normalize();

  // 1. 对所有候选装甲板做 PnP，剔除重投影误差大/距离异常的结果。
  std::vector<Observation> observations;
  observations.reserve(armors.size());
  for (const Armor& armor : armors) {
    if (auto observation = observe_armor(armor, q, calibration)) {
      observations.push_back(*observation);
    }
  }

  // 1.5 整车滤波器（第一轮修改）：
  //     跨帧同板关联（vehicle_assoc.hpp）→ 每帧最多一条同板连续观测更新 EKF
  //     → 可信度状态机决定是否允许接管。原始观测全部保留给单板 CA 使用。
  // 阶段0诊断：begin_frame 记录帧级信息与跨帧配对候选，
  //           obs_row 记录实际进入 EKF 的观测（含关联信息）。
  diag_log().begin_frame(timestamp, armors.size(), observations, state);
  std::vector<VehicleAssocObs> assoc_obs;
  assoc_obs.reserve(observations.size());
  for (const Observation& o : observations) {
    assoc_obs.push_back(
        {o.p_world.x(), o.p_world.y(), o.p_world.z(), o.world_yaw});
  }
  const vehicle_assoc::AssocResult assoc =
      vehicle_assoc::associate(state.vehicle, assoc_obs, timestamp);
  VehicleObsDiag obs_diag;
  if (assoc.has_link) {
    vehicle_observe(state.vehicle, observations[assoc.cur_idx], timestamp,
                    &obs_diag);
    diag_log().obs_row(obs_diag, timestamp, assoc);
  }
  // 第十轮：统一车辆相位模型吃本帧**全部**观测（任意板，槽位关联在模型
  // 内部按预测完成）。同板关联仍只喂 EKF（车心/速度平滑），两者并行。
  // 板数 N 从车辆模型配置（kPlateCount）读入，不在多个文件重复硬编码。
  state.vehicle.plate_count = kPlateCount;
  state.vehicle.rotation.set_plate_count(state.vehicle.plate_count);
  for (const Observation& o : observations) {
    state.vehicle.rotation.add(o.p_world.x(), o.p_world.y(), o.p_world.z(),
                               o.world_yaw, timestamp);
  }
  {
    const bool rm_predict_ok = state.vehicle.rotation.predict_ok(timestamp);
    // 第十轮：接管证据以统一车辆相位模型为准——被接受证据 = EKF 接受
    // 或 RM 接受本帧观测；一致性参照用 RM 的 ω·dt（EKF 发散时其 ω 参照
    // 会把一致链清零，证据永远积累不起来）。
    const bool rm_accepted = state.vehicle.rotation.accepted_last_add();
    const double omega_dt_pred_rad = assoc.has_link
        ? state.vehicle.rotation.omega() * assoc.dt_s
        : 0.0;
    vehicle_assoc::update_trust(state.vehicle, timestamp, assoc,
                                omega_dt_pred_rad,
                                obs_diag.accepted || rm_accepted,
                                state.vehicle.rotation.valid(), rm_predict_ok);
  }
  // 第十二轮：模型选择（每帧执行，含无观测帧）——按整车角速度 + 迟滞在
  // CA（平移/静止）与 RM（旋转）两个独立分支间选择；RM 可靠性过期后
  // 立即退出旋转分支，不再使用过期预测。ω 优先用 RM 的位置角回归值
  // （无系统偏差），RM 未可靠前用 EKF 的 ω 作过渡估计。
  {
    const bool rm_ready = state.vehicle.rotation.predict_ok(timestamp);
    const double omega_sel =
        rm_ready ? state.vehicle.rotation.omega() : state.vehicle.x(7);
    state.model_selector.update(omega_sel, rm_ready);
  }
  vehicle_assoc::store_prev_frame(state.vehicle, assoc_obs, timestamp);

  // 第十二轮：CA/RM 两个独立预测分支。模型选择器决定本帧走哪条分支：
  // RM 模式才允许整车模型接管输出；CA 模式（平移/静止）直接使用 CA 输出，
  // 整车模型的状态估计/预测不参与、不污染 CA 路径。
  const bool rm_mode =
      state.model_selector.mode() == training::model_selector::Mode::RM;
  if (observations.empty()) {
    mark_missed(state, timestamp);
    if (rm_mode) {
      if (auto vt = vehicle_target(state.vehicle, timestamp)) {
        vt->fresh_observation = assoc.has_link;  // 无观测帧，必然为 false
        return vt;
      }
    }
    return hold_target(state, timestamp);
  }

  // 2. 数据关联：用上一帧位置/速度预测当前位置，选最近的候选。
  double prediction_dt = 0.0;
  if (state.initialized) {
    prediction_dt = seconds_between(timestamp, state.last_update);
    prediction_dt = std::clamp(prediction_dt, 0.0, kLostTimeout);
  }
  const std::optional<Observation> selected =
      choose_observation(observations, state, prediction_dt);
  if (!selected) {
    mark_missed(state, timestamp);
    if (rm_mode) {
      if (auto vt = vehicle_target(state.vehicle, timestamp)) {
        vt->fresh_observation = assoc.has_link;
        return vt;
      }
    }
    return hold_target(state, timestamp);
  }
  const Observation& observation = *selected;
  state.has_reprojection_error = true;
  state.last_reprojection_error = observation.reprojection_error;
  state.pose_axes =
      project_pose_axes(observation.rvec, observation.tvec, calibration);
  state.has_pose = true;

  // 3. 第一帧：只记录位置，不输出速度 0（速度 0 会被第五讲当成“目标静止”）。
  if (!state.initialized) {
    if (!state.has_previous) {
      state.has_previous = true;
      state.previous_position = observation.p_world;
      state.previous_time = timestamp;
      state.has_last_seen = true;
      state.last_seen = timestamp;
      state.has_prediction = false;
      state.has_prediction_error = false;
      return std::nullopt;
    }

    const double dt = seconds_between(timestamp, state.previous_time);
    if (!(dt > 0.0) || dt > kMaxDt) {
      state.previous_position = observation.p_world;
      state.previous_time = timestamp;
      state.has_last_seen = true;
      state.last_seen = timestamp;
      state.has_prediction = false;
      state.has_prediction_error = false;
      return std::nullopt;
    }

    // 第二帧：两帧位置差作为初始速度，初始化匀速卡尔曼滤波器。
    const Eigen::Vector3d initial_velocity =
        (observation.p_world - state.previous_position) / dt;
    // 第七轮：初始化速度物理上界门。跨物体配对（换靶瞬间：旧靶板→新靶板、
    // 能量机关灯条等）在单帧内产生 0.1m+ 位置跳变 → v0 远超训练靶物理上限
    // （平移靶峰值 0.79 m/s）。此时判定两帧不是同一目标，退回第一帧重新等
    // 配对——从源头阻止坏 v0 污染滤波器（实测 v=2.3、a=2.9 均由此产生）。
    if (initial_velocity.norm() > kCaInitMaxSpeed) {
      ++ca_init_rejections_;
      state.previous_position = observation.p_world;
      state.previous_time = timestamp;
      state.has_last_seen = true;
      state.last_seen = timestamp;
      return std::nullopt;
    }
    initialize_filter(state, observation.p_world, initial_velocity, timestamp);
    state.has_previous = false;
    state.has_last_seen = true;
    state.last_seen = timestamp;
    state.has_prediction = false;
    state.has_prediction_error = false;

    Target target;
    target.position = state.x.head<3>();
    target.velocity = state.x.segment<3>(3);
    target.acceleration = state.x.segment<3>(6);
    target.fresh_observation = true;  // 两帧初始化来自新观测
    if (kDebugPrint) {
      print_debug(armors, observations, observation, target, 0.0, false);
    }
    return target;
  }

  // 4. 后续帧：先预测到当前时刻，再用 PnP 测量更新。
  const double dt = seconds_between(timestamp, state.last_update);
  if (!(dt > 0.0) || dt > kMaxDt) {
    // 时间戳重复/倒退或间隔太大：重置，回到“第一帧”状态。
    state.reset();
    state.has_previous = true;
    state.previous_position = observation.p_world;
    state.previous_time = timestamp;
    state.has_last_seen = true;
    state.last_seen = timestamp;
    return std::nullopt;
  }

  kalman_predict(state, dt);
  kalman_update(state, observation.p_world);
  state.last_update = timestamp;
  state.has_last_seen = true;
  state.last_seen = timestamp;

  Target target;
  target.position = state.x.head<3>();
  target.velocity = state.x.segment<3>(3);
  target.acceleration = state.x.segment<3>(6);
  target.fresh_observation = true;  // 刚用新观测更新
  target.vehicle_trust = static_cast<int>(state.vehicle.trust);

  // 4.5 整车模型接管（仅 RM 分支）：旋转靶时输出整车状态
  //     （含选板所需 yaw/omega/半径），预测框也换用整车预测
  //     （命中时刻最正对枪口的那块板），不再跳过。
  if (rm_mode) {
    if (auto vt = vehicle_target(state.vehicle, timestamp)) {
      vt->fresh_observation = assoc.has_link;
      draw_vehicle_prediction(state, *vt, observation, q, calibration);
      if (kDebugPrint) print_vehicle_debug(state.vehicle, state);
      return vt;
    }
  }

  // 5. n ms 预测：p_pred = p_now + v * n，必须在世界系做。
  // n 默认 250 ms，由 TrackingState::prediction_horizon 提供，可运行时修改。
  state.has_prediction = false;
  double horizon = state.prediction_horizon;
  if (!std::isfinite(horizon) || horizon <= 0.0) horizon = 0.25;
  const Eigen::Vector3d predicted_position =
      target.position + target.velocity * horizon +
      0.5 * target.acceleration * horizon * horizon;
  if (predicted_position.allFinite()) {
    const Eigen::Vector3d predicted_camera =
        world_to_camera(predicted_position, q, calibration);
    const cv::Point2f current_pixel =
        project_camera_point(to_eigen(observation.tvec), calibration);
    if (predicted_camera.z() > 0.05) {
      const cv::Point2f predicted_pixel =
          project_camera_point(predicted_camera, calibration);
      const cv::Point2f shift = predicted_pixel - current_pixel;
      if (std::isfinite(shift.x) && std::isfinite(shift.y)) {
        for (std::size_t i = 0; i < observation.corners.size(); ++i) {
          state.predicted_corners[i] = observation.corners[i] + shift;
        }
        state.has_prediction = true;
        state.pending_predictions.push_back(
            TrackingState::PendingPrediction{
                timestamp +
                    std::chrono::duration_cast<TimePoint::duration>(
                        std::chrono::duration<double>(horizon)),
                predicted_position});
      }
    }
  }

  // 6. 到了预测检验时刻：用当前 PnP 测量位置和当时的预测位置比较。
  while (!state.pending_predictions.empty() &&
         state.pending_predictions.front().due <= timestamp) {
    state.last_prediction_error =
        (observation.p_world - state.pending_predictions.front().position)
            .norm();
    state.has_prediction_error = true;
    state.pending_predictions.pop_front();
  }
  while (state.pending_predictions.size() > 64) {
    state.pending_predictions.pop_front();
  }

  if (kDebugPrint) {
    print_debug(armors, observations, observation, target,
                state.last_prediction_error, state.has_prediction_error);
  }
  return target;
}
}  // namespace training
