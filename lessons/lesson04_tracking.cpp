#include "lessons.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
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
constexpr double kMahalanobisGate = 11.34;   // 3 自由度卡方 99%，硬门控

// 卡尔曼参数。CA 模型：过程噪声由“加加速度”刻画，R 由 PnP 位置噪声刻画。
constexpr double kProcessJerkVariance = 0.2;           // m^2/s^5
constexpr double kMeasurementVariance = 0.008 * 0.008; // m^2，PnP 位置噪声约 2~8 mm
constexpr double kInitialPositionVariance = 0.10 * 0.10;  // m^2
constexpr double kInitialVelocityVariance = 1.0 * 1.0;    // (m/s)^2
constexpr double kInitialAccelerationVariance = 3.0 * 3.0;  // (m/s^2)^2

// --- 整车滤波器参数（旋转靶）---
constexpr int kPlateCount = 4;                        // 哨兵/步兵 4 块板，90° 间隔
constexpr double kPlateRadiusPrior = 0.21;            // m，训练哨兵装甲半径（D004 测量）
constexpr double kVehicleYawMeasSigma = 0.03;         // rad，PnP 板朝向噪声约 1.7°
constexpr double kVehicleYawMeasVariance =
    kVehicleYawMeasSigma * kVehicleYawMeasSigma;
constexpr double kVehicleSlotGate = 0.7;              // rad，槽位匹配最大角误差
constexpr double kVehicleMahalanobisGate = 13.3;      // 卡方(4, 99%)，硬门控
constexpr double kVehicleInitYawDelta = 0.5;          // rad，两帧同板判定的最大朝向差
constexpr double kVehicleMaxRejections = 15;          // 连续拒观测超限 → 重新初始化
constexpr double kVehicleActiveOmega = 0.8;           // rad/s，|omega| 超过才算旋转靶
constexpr double kVehicleActiveUpdates = 10;          // 初始化后至少成功更新次数
constexpr double kVehicleActiveOmegaVar = 0.1 * 0.1;  // omega 方差低于它才输出（收敛门）
constexpr double kVehicleCenterPosNoise = 1e-4;       // m^2/s，车心位置过程噪声密度
constexpr double kVehicleCenterVelNoise = 0.05;       // (m/s)^2/s，车心速度过程噪声密度
constexpr double kVehicleRadiusNoise = 1e-6;          // m^2/s，半径过程噪声密度
constexpr double kVehicleThetaNoise = 1e-6;           // rad^2/s，theta 过程噪声密度
constexpr double kVehicleOmegaNoise = 1e-3;           // (rad/s)^2/s，omega 过程噪声密度

constexpr bool kDebugPrint = true;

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

Eigen::Matrix<double, 9, 9> vehicle_transition(double dt) {
  Eigen::Matrix<double, 9, 9> f = Eigen::Matrix<double, 9, 9>::Identity();
  f.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
  f(7, 8) = dt;
  return f;
}

Eigen::Matrix<double, 9, 9> vehicle_process_noise(double dt) {
  Eigen::Matrix<double, 9, 9> q = Eigen::Matrix<double, 9, 9>::Zero();
  q(0, 0) = q(1, 1) = q(2, 2) = kVehicleCenterPosNoise * dt;
  q(3, 3) = q(4, 4) = q(5, 5) = kVehicleCenterVelNoise * dt;
  q(6, 6) = kVehicleRadiusNoise * dt;
  q(7, 7) = kVehicleThetaNoise * dt;
  q(8, 8) = kVehicleOmegaNoise * dt;
  return q;
}

void vehicle_predict(VehicleFilter& vehicle, double dt) {
  const Eigen::Matrix<double, 9, 9> f = vehicle_transition(dt);
  vehicle.x = f * vehicle.x;
  vehicle.P = f * vehicle.P * f.transpose() + vehicle_process_noise(dt);
}

// 槽位匹配 + EKF 更新。返回 false 表示该观测被拒（换板噪声/坏 PnP/发散）。
bool vehicle_update(VehicleFilter& vehicle, const Observation& observation,
                    TimePoint timestamp) {
  const double theta = vehicle.x(7);
  // 离观测朝向最近的槽位：i* = round(wrap(θ_obs - θ) * N / 2π)
  const int slot = static_cast<int>(std::lround(
      wrap_pi(observation.world_yaw - theta) * kPlateCount / (2.0 * kPi)));
  const double phi = theta + slot * 2.0 * kPi / kPlateCount;
  const double residual_yaw = wrap_pi(observation.world_yaw - phi);
  if (std::abs(residual_yaw) > kVehicleSlotGate) return false;

  const Eigen::Vector3d u = plate_direction(phi);
  const Eigen::Vector3d u_prime(-std::sin(phi), std::cos(phi), 0.0);
  const Eigen::Vector3d predicted =
      vehicle.x.head<3>() + vehicle.x(6) * u;

  // 测量雅可比：h = [c + r*u(φ); φ]
  Eigen::Matrix<double, 4, 9> h = Eigen::Matrix<double, 4, 9>::Zero();
  h.block<3, 3>(0, 0).setIdentity();
  h.block<3, 1>(0, 6) = u;
  h.block<3, 1>(0, 7) = vehicle.x(6) * u_prime;
  h(3, 7) = 1.0;

  Eigen::Matrix4d r = Eigen::Matrix4d::Zero();
  r(0, 0) = r(1, 1) = r(2, 2) = kMeasurementVariance;
  r(3, 3) = kVehicleYawMeasVariance;

  const Eigen::Matrix4d s = h * vehicle.P * h.transpose() + r;
  const Eigen::Matrix4d s_inv = s.inverse();
  if (!s_inv.allFinite()) return false;

  Eigen::Vector4d innovation;
  innovation.head<3>() = observation.p_world - predicted;
  innovation(3) = residual_yaw;

  // 马氏硬门控：挡住换板瞬间的坏 PnP（边缘朝向的板朝向/位置都不可靠）。
  const double d2 = innovation.transpose() * s_inv * innovation;
  if (!std::isfinite(d2) || d2 > kVehicleMahalanobisGate) return false;

  const Eigen::Matrix<double, 9, 4> k =
      vehicle.P * h.transpose() * s_inv;
  vehicle.x += k * innovation;
  vehicle.P =
      (Eigen::Matrix<double, 9, 9>::Identity() - k * h) * vehicle.P;
  ++vehicle.updates;
  vehicle.rejections = 0;
  vehicle.last_update = timestamp;
  vehicle.last_plate = observation.p_world;
  return true;
}

// 每个观测都喂给整车滤波器：先预测到当前时刻，再槽位匹配 + 更新。
void vehicle_observe(VehicleFilter& vehicle, const Observation& observation,
                     TimePoint timestamp) {
  if (vehicle.initialized) {
    const double dt = std::clamp(
        seconds_between(timestamp, vehicle.last_update), 0.0, kMaxDt);
    if (dt > 0.0) vehicle_predict(vehicle, dt);
    if (!vehicle_update(vehicle, observation, timestamp)) {
      ++vehicle.rejections;
      // 换靶后旧状态永远对不上新目标：连续拒观测超限就重新初始化。
      if (vehicle.rejections > kVehicleMaxRejections) vehicle.reset();
    }
    return;
  }

  // 初始化：同一块板的两帧 → omega ≈ Δθ/Δt，车心 = p - r0*u(θ)。
  if (!vehicle.has_last_obs) {
    vehicle.has_last_obs = true;
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  const double dt = seconds_between(timestamp, vehicle.last_obs_time);
  if (!(dt > 0.0) || dt > kMaxDt) {
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  if (std::abs(wrap_pi(observation.world_yaw - vehicle.last_obs_yaw)) >
      kVehicleInitYawDelta) {
    // 两帧之间换了板：把当前观测当作新的第一帧，等下一帧同板再初始化。
    vehicle.last_obs_yaw = observation.world_yaw;
    vehicle.last_obs_time = timestamp;
    return;
  }
  const double omega0 =
      wrap_pi(observation.world_yaw - vehicle.last_obs_yaw) / dt;
  const double theta0 = observation.world_yaw;
  const Eigen::Vector3d u0 = plate_direction(theta0);
  vehicle.x << observation.p_world - kPlateRadiusPrior * u0, 0.0, 0.0, 0.0,
      kPlateRadiusPrior, theta0, omega0;
  vehicle.P.setZero();
  vehicle.P(0, 0) = vehicle.P(1, 1) = vehicle.P(2, 2) = 0.3 * 0.3;
  vehicle.P(3, 3) = vehicle.P(4, 4) = vehicle.P(5, 5) = 1.0 * 1.0;
  vehicle.P(6, 6) = 0.1 * 0.1;
  vehicle.P(7, 7) = 0.05 * 0.05;
  vehicle.P(8, 8) = 0.5 * 0.5;
  vehicle.initialized = true;
  vehicle.updates = 0;
  vehicle.rejections = 0;
  vehicle.last_update = timestamp;
  vehicle.last_plate = observation.p_world;
  vehicle.has_last_obs = false;
}

// 整车模型是否成熟到可以接管输出：
//   已初始化、最近仍被更新、|omega| 明显是旋转靶、omega 方差已收敛。
bool vehicle_active(const VehicleFilter& vehicle, TimePoint timestamp) {
  return vehicle.initialized && vehicle.updates >= kVehicleActiveUpdates &&
         std::abs(vehicle.x(8)) >= kVehicleActiveOmega &&
         vehicle.P(8, 8) < kVehicleActiveOmegaVar &&
         seconds_between(timestamp, vehicle.last_update) <= kLostTimeout;
}

std::optional<Target> vehicle_target(const VehicleFilter& vehicle,
                                     TimePoint timestamp) {
  if (!vehicle_active(vehicle, timestamp)) return std::nullopt;
  Target target;
  target.has_vehicle = true;
  // position 只作第五讲的初始猜测（迭代里会被整车预测覆盖）；
  // velocity/acceleration 用整车中心量，避免触发尖峰门控。
  target.position = vehicle.last_plate;
  target.velocity = vehicle.x.segment<3>(3);
  target.acceleration.setZero();
  target.center = vehicle.x.head<3>();
  target.center_velocity = vehicle.x.segment<3>(3);
  target.yaw = vehicle.x(7);
  target.omega = vehicle.x(8);
  target.radius = vehicle.x(6);
  target.plate_count = kPlateCount;
  return target;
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
            << ")";
  if (has_prediction_error) {
    std::cout << " pred_err=" << prediction_error << "m";
  }
  std::cout << " corners=";
  for (const auto& corner : selected.corners) {
    std::cout << "(" << corner.x << "," << corner.y << ")";
  }
  std::cout << '\n';
}

void print_vehicle_debug(const VehicleFilter& vehicle) {
  static int counter = 0;
  if (++counter % 30 != 0) return;
  std::cout << std::fixed << std::setprecision(3)
            << "[lesson04-vehicle] center=(" << vehicle.x(0) << ", "
            << vehicle.x(1) << ", " << vehicle.x(2) << ")"
            << " vc=(" << vehicle.x(3) << ", " << vehicle.x(4) << ", "
            << vehicle.x(5) << ")"
            << " r=" << vehicle.x(6)
            << " theta=" << vehicle.x(7) * 180.0 / kPi << "deg"
            << " omega=" << vehicle.x(8) << "rad/s"
            << " omega_sigma=" << std::sqrt(vehicle.P(8, 8)) << "rad/s"
            << " updates=" << vehicle.updates
            << " last_plate=(" << vehicle.last_plate.x() << ", "
            << vehicle.last_plate.y() << ", " << vehicle.last_plate.z() << ")"
            << '\n';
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

  // 1.5 整车滤波器：和单板 CA 并行运行，每个观测做槽位匹配 + 更新。
  //     旋转靶时它接管输出；静止/平移靶时 |omega| 小，永远不激活。
  for (const Observation& observation : observations) {
    vehicle_observe(state.vehicle, observation, timestamp);
  }

  if (observations.empty()) {
    mark_missed(state, timestamp);
    if (auto vt = vehicle_target(state.vehicle, timestamp)) return vt;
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
    if (auto vt = vehicle_target(state.vehicle, timestamp)) return vt;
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

  // 4.5 整车模型接管：旋转靶时输出整车状态（含选板所需 yaw/omega/半径），
  //     跳过单板 CA 的可视化预测（换板期间单板预测框是垃圾）。
  if (auto vt = vehicle_target(state.vehicle, timestamp)) {
    if (kDebugPrint) print_vehicle_debug(state.vehicle);
    return vt;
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
