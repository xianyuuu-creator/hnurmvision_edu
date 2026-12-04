#include "armor_plate.hpp"
#include "hit_solver.hpp"
#include "lessons.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace training {
namespace {

// 装甲板统一矩形模型：物理尺寸/物体局部四角/世界系摆放定义在
// include/armor_plate.hpp（E028 任务二），本文件与 hit_solver 默认先验
// 共用同一套定义，不再本地内联一份。
using armor_plate::corners_world;
using armor_plate::kHeight;
using armor_plate::kWidth;
using armor_plate::object_points;

constexpr double kMaxDt = 0.5;               // s，超过就认为跟踪断掉
constexpr double kLostTimeout = 0.2;         // s，无观测超过它彻底重置
constexpr double kReprojectionLimit = 2.5;   // px，坏 PnP 会到 3.5px
// IPPE 候选解板法线世界 z 分量上限（E030 任务三）：板竖直、法线近水平，
// 镜像候选解常伴随明显倾斜，超限即判无效。
constexpr double kPnPMaxNormalTiltZ = 0.6;   // ≈ sin(36°)
constexpr double kMaxTargetRange = 15.0;     // m，明显跑飞的结果直接丢弃
constexpr double kAssociationGate = 0.15;    // m，欧氏粗门控，防换板/坏观测
// CA 两帧初始化的速度物理上界（训练靶峰值 0.79 m/s × 1.5），用于拒绝
// 跨物体配对。
constexpr double kCaInitMaxSpeed = 1.2;      // m/s
constexpr double kMahalanobisGate = 11.34;   // 3 自由度卡方 99%，硬门控

// ---- 平移 EKF 参数（E029：纯平移 9 维，不估计旋转）----
// 状态 x = [p(3), v(3), a(3)]（世界系）。过程模型 = CA；观测 = 检测器
// 原始图像四角（去畸变归一化坐标），矩形模型 + **当前帧 PnP 朝向**
// （外部姿态输入，非滤波状态）+ 相机内参 + 位姿变换链的透视投影
// （非线性），位置雅可比 + Joseph 形式协方差更新。
constexpr double kProcessJerkVariance = 0.05;          // m^2/s^5，位置链"加加速度"噪声
constexpr double kEkfPixelNoise = 1.0;                 // px，角点测量噪声标准差（E029：按实际检测噪声口径）
constexpr double kEkfCornerGate = 20.09;               // chi2(8, 0.99)，角点创新硬门控
constexpr double kInitialPositionVariance = 0.10 * 0.10;  // m^2
constexpr double kInitialVelocityVariance = 1.0 * 1.0;    // (m/s)^2
constexpr double kInitialAccelerationVariance = 3.0 * 3.0;  // (m/s^2)^2
// 关联门控的观测位置噪声（PnP 位置噪声约 2~8 mm，旧 kMeasurementVariance
// 口径；EKF 观测为角点，此常量只用于关联/粗门控）。
constexpr double kAssociationPositionVariance = 0.008 * 0.008;  // m^2
// 两帧差分初始化速度的协方差：v0 = (p1−p0)/dt，差分把两次 PnP 位置噪声
// 放大为 σ_v0² = 2·σ_p²/dt²（σ_p 取关联门控口径 8 mm）——不把差分结果
// 当成无误差真值（E029 第 8 条），并夹到合理区间。
constexpr double kInitDiffPositionVariance = 0.008 * 0.008;  // m^2，σ_p²
// RM→CA 切换播种协方差（继承 RM 估计，略放宽）。
constexpr double kSeedPositionVariance = 0.05 * 0.05;   // m^2
constexpr double kSeedVelocityVariance = 0.5 * 0.5;     // (m/s)^2

// --- 旋转靶（RM：整车统一相位模型）参数 ---
// 板到车心的水平半径由 rotation::Model 的圆拟合估计（首轮以 0.21 m
// 设备参数做强先验），不在此固定。
constexpr int kPlateCount = 4;  // 4 块板，90° 间隔（车辆模型配置）

constexpr bool kDebugPrint = true;

// 诊断：CA 两帧初始化被速度上界门拒绝的累计次数。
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

double seconds_between(TimePoint newer, TimePoint older) {
  return std::chrono::duration<double>(newer - older).count();
}

double wrap_pi(double angle) { return std::remainder(angle, 2.0 * kPi); }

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
  // PnP 位姿下的 4 角点世界坐标（左上/右上/右下/左下，与检测角点序
  // 一致），供整车模型安装几何估计（反变换到车体坐标系）。
  std::array<Eigen::Vector3d, 4> corners_world{};
  double reprojection_error = 0.0;   // px
  double area = 0.0;                 // px^2，用于第一帧选最大目标
  double world_yaw = 0.0;            // 板外法线的水平朝向角，rad，指向相机一侧
};

// PnP + 相机 -> 云台 -> 模型 -> map -> 世界系。返回 nullopt 表示这块板不可用。
// IPPE 候选解的板法线世界朝向（E030 任务三）：验证旋转矩阵有效（行列
// 式≈1）且板法线符合项目约定（板竖直：法线近水平，|n_world.z| 受限），
// 返回指向相机一侧的法线世界水平朝向角。
bool candidate_world_yaw(const cv::Vec3d& rvec, const cv::Vec3d& tvec,
                         const Eigen::Quaterniond& q,
                         const CameraCalibration& calibration, double* yaw) {
  cv::Mat rotation;
  cv::Rodrigues(cv::Mat(rvec), rotation);
  if (rotation.empty() || rotation.rows != 3 || rotation.cols != 3)
    return false;
  double det = 0.0;
  for (int c = 0; c < 3; ++c) {
    det += rotation.at<double>(0, c) *
           (rotation.at<double>(1, (c + 1) % 3) *
                rotation.at<double>(2, (c + 2) % 3) -
            rotation.at<double>(1, (c + 2) % 3) *
                rotation.at<double>(2, (c + 1) % 3));
  }
  if (!std::isfinite(det) || std::abs(det - 1.0) > 1e-3) return false;
  const Eigen::Vector3d p_cam(tvec[0], tvec[1], tvec[2]);
  Eigen::Vector3d normal_camera(rotation.at<double>(0, 2),
                                rotation.at<double>(1, 2),
                                rotation.at<double>(2, 2));
  if (!normal_camera.allFinite()) return false;
  if (normal_camera.dot(-p_cam) < 0.0) normal_camera = -normal_camera;
  const Eigen::Vector3d normal_world =
      map_to_world() *
      (q * (gimbal_to_model() *
            (calibration.camera_to_gimbal * normal_camera)));
  if (!normal_world.allFinite() ||
      std::abs(normal_world.z()) > kPnPMaxNormalTiltZ) {
    return false;  // 板竖直约定：法线必须近水平
  }
  *yaw = std::atan2(normal_world.y(), normal_world.x());
  return true;
}

std::optional<Observation> observe_armor(const Armor& armor,
                                         const Eigen::Quaterniond& q,
                                         const CameraCalibration& calibration,
                                         double yaw_prior,
                                         bool has_yaw_prior) {
  const std::vector<cv::Point3f> object_points_v(object_points().begin(),
                                                 object_points().end());
  const std::vector<cv::Point2f> image_points(armor.corners.begin(),
                                              armor.corners.end());

  // E030 任务三：IPPE 平面姿态多解——取两个候选解，逐个做有效性筛选
  // （角点在相机前方 / 旋转矩阵有效 / 重投影误差 / 法线约定），再按
  // 同一已关联目标的历史朝向选连续解；无历史时取重投影误差更小者；
  // 两解均无效则拒绝本次姿态观测（不输出未经验证的 world_yaw）。
  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  std::vector<double> reproj_errors;
  const int n_solutions = cv::solvePnPGeneric(
      object_points_v, image_points, calibration.matrix,
      calibration.distortion, rvecs, tvecs, false, cv::SOLVEPNP_IPPE,
      cv::noArray(), cv::noArray(), reproj_errors);

  struct Candidate {
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    double reproj = 1e9;
    double yaw = 0.0;
    bool valid = false;
  };
  Candidate chosen;
  double best_yaw_distance = 1e9;
  double best_reproj = 1e9;
  bool any_valid = false;
  for (int s = 0; s < n_solutions; ++s) {
    if (rvecs[s].empty() || tvecs[s].empty()) continue;
    const cv::Vec3d rv(rvecs[s].at<double>(0), rvecs[s].at<double>(1),
                       rvecs[s].at<double>(2));
    const cv::Vec3d tv(tvecs[s].at<double>(0), tvecs[s].at<double>(1),
                       tvecs[s].at<double>(2));
    // 1) 板中心与四个角点必须都在相机前方。
    if (!std::isfinite(tv[2]) || tv[2] <= 1e-3) continue;
    cv::Mat rot;
    cv::Rodrigues(cv::Mat(rv), rot);
    if (rot.empty()) continue;
    bool all_front = true;
    for (const cv::Point3f& obj : object_points_v) {
      const double z = rot.at<double>(2, 0) * obj.x +
                       rot.at<double>(2, 1) * obj.y + tv[2];
      if (!(z > 1e-3)) {
        all_front = false;
        break;
      }
    }
    if (!all_front) continue;
    // 2) 旋转矩阵有效 + 板法线约定（板竖直，法线近水平）。
    double yaw = 0.0;
    if (!candidate_world_yaw(rv, tv, q, calibration, &yaw)) continue;
    // 3) 重投影误差。
    std::vector<cv::Point2f> reprojected;
    cv::projectPoints(object_points_v, cv::Mat(rv), cv::Mat(tv),
                      calibration.matrix, calibration.distortion, reprojected);
    if (reprojected.size() != image_points.size()) continue;
    double sum_error = 0.0;
    for (std::size_t i = 0; i < image_points.size(); ++i) {
      sum_error += cv::norm(reprojected[i] - image_points[i]);
    }
    const double reproj = sum_error / static_cast<double>(image_points.size());
    if (!std::isfinite(reproj) || reproj > kReprojectionLimit) continue;

    // 4) 有效候选：同一目标历史存在 → 选法线朝向与历史最连续的；
    //    否则选重投影误差更小者。
    any_valid = true;
    const double yaw_distance =
        has_yaw_prior ? std::abs(wrap_pi(yaw - yaw_prior)) : 0.0;
    const bool better =
        has_yaw_prior
            ? (yaw_distance < best_yaw_distance ||
               (yaw_distance == best_yaw_distance && reproj < best_reproj))
            : (reproj < best_reproj);
    if (better) {
      chosen = Candidate{rv, tv, reproj, yaw, true};
      best_yaw_distance = yaw_distance;
      best_reproj = reproj;
    }
  }
  if (!any_valid || !chosen.valid) return std::nullopt;

  const cv::Vec3d& rvec = chosen.rvec;
  const cv::Vec3d& tvec = chosen.tvec;
  const double reprojection_error = chosen.reproj;

  const Eigen::Vector3d p_cam(tvec[0], tvec[1], tvec[2]);
  if (!p_cam.allFinite()) return std::nullopt;

  Observation observation;
  observation.rvec = rvec;
  observation.tvec = tvec;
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

  observation.world_yaw = chosen.yaw;

  // 4 角点世界坐标（与板中心同一变换链，PnP 位姿下的板几何观测），
  // 供整车模型安装几何估计（检测只校正模型参数，不替换预测几何）。
  {
    cv::Mat rotation;
    cv::Rodrigues(cv::Mat(rvec), rotation);
    Eigen::Matrix3d rot_cam;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) rot_cam(r, c) = rotation.at<double>(r, c);
    const auto to_world = [&](const Eigen::Vector3d& p_cam_local) {
      const Eigen::Vector3d p_g =
          calibration.camera_to_gimbal * p_cam_local +
          calibration.camera_to_gimbal_translation;
      return map_to_world() * (q * (gimbal_to_model() * p_g));
    };
    for (std::size_t i = 0; i < object_points().size() && i < 4; ++i) {
      const cv::Point3f& obj = object_points()[i];
      const Eigen::Vector3d p_obj(obj.x, obj.y, obj.z);
      observation.corners_world[i] =
          to_world(rot_cam * p_obj + to_eigen(observation.tvec));
    }
  }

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

// ---------------- 平移 EKF（E028 任务一）----------------
// 状态 x = [p(3), v(3), a(3), ψ, ψ̇]（世界系，索引见 TrackingState）。
// 过程模型：CA（位置/速度/加速度），纯平移，不估计旋转（E029）。
// 观测模型：z = 检测器原始图像四角经 cv::undistortPoints 的归一化坐标
// （8 维）——h(x) 把矩形模型四角按 EKF 预测位置 + **当前帧 PnP 朝向**
// （外部姿态输入）经 世界→相机 位姿变换链做透视投影（归一化坐标），
// 对状态非线性（透视除法），位置雅可比逐角点组装；协方差用 Joseph
// 形式保证数值对称稳定。R 按坐标轴分别用 fx/fy 把像素噪声换算到归一
// 化像平面：R_x=(σpx/fx)²、R_y=(σpx/fy)²。

using StateVector = TrackingState::StateVector;
using StateCovariance = TrackingState::StateCovariance;

StateCovariance transition_matrix(double dt) {
  StateCovariance f = StateCovariance::Identity();
  const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
  f.block<3, 3>(TrackingState::kPos, TrackingState::kVel) = dt * i;
  f.block<3, 3>(TrackingState::kPos, TrackingState::kAcc) = 0.5 * dt * dt * i;
  f.block<3, 3>(TrackingState::kVel, TrackingState::kAcc) = dt * i;
  return f;
}

StateCovariance process_noise(double dt) {
  StateCovariance q = StateCovariance::Zero();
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

void ekf_predict(TrackingState& state, double dt) {
  const StateCovariance f = transition_matrix(dt);
  state.x = f * state.x;
  state.P = f * state.P * f.transpose() + process_noise(dt);
  state.P = 0.5 * (state.P + state.P.transpose());
}

// 检测器角点 → 去畸变归一化坐标（与观测模型 h(x) 同一口径；无畸变时
// 等价于 (u−cx)/fx, (v−cy)/fy）。
bool undistort_corners(const std::array<cv::Point2f, 4>& corners,
                       const CameraCalibration& calibration,
                       std::array<cv::Point2f, 4>& out) {
  std::vector<cv::Point2f> src(corners.begin(), corners.end());
  std::vector<cv::Point2f> dst;
  cv::undistortPoints(src, dst, calibration.matrix, calibration.distortion);
  if (dst.size() != 4) return false;
  for (std::size_t i = 0; i < 4; ++i) {
    if (!std::isfinite(dst[i].x) || !std::isfinite(dst[i].y)) return false;
    out[i] = dst[i];
  }
  return true;
}

// 观测模型 h(x)：把 EKF 预测位置 + 当前帧 PnP 朝向（外部姿态输入）下的
// 矩形四角经 世界→相机 变换链投影到归一化像平面（8 维）。q/calibration/
// plate_yaw 为本帧已知量（板朝向由检测/PnP 提供，不在滤波状态内）。
// 相机链仿射部分 A·p_w + b 与 world_to_camera 完全一致（含 imu_q 姿态：
// 世界→map→model(q)→云台→相机）。雅可比只含位置块（8×9）。
void ekf_observation_model(const StateVector& x, double plate_yaw,
                           const Eigen::Quaterniond& q,
                           const CameraCalibration& calibration,
                           Eigen::Matrix<double, 8, 1>& h,
                           Eigen::Matrix<double, 8, 9>& jacobian) {
  const Eigen::Matrix3d a =
      calibration.camera_to_gimbal.transpose() *
      gimbal_to_model().transpose() * q.conjugate().toRotationMatrix() *
      map_to_world().transpose();
  const Eigen::Vector3d b =
      -calibration.camera_to_gimbal.transpose() *
      calibration.camera_to_gimbal_translation;
  const Eigen::Vector3d p_world = x.head<3>();
  const auto cw = corners_world(p_world, plate_yaw);
  h.setZero();
  jacobian.setZero();
  for (std::size_t i = 0; i < 4; ++i) {
    const Eigen::Vector3d p_cam = a * cw[i] + b;
    const double z = p_cam.z();
    if (!(z > 1e-6)) {
      h.setZero();
      jacobian.setZero();
      return;  // 角点在相机后方：观测不可用（调用方据此跳过更新）
    }
    const double inv_z = 1.0 / z;
    h(2 * i) = p_cam.x() * inv_z;
    h(2 * i + 1) = p_cam.y() * inv_z;
    // ∂(x/z, y/z)/∂p_cam；∂p_cam/∂p_world = A。
    Eigen::Matrix<double, 2, 3> dh_dcam;
    dh_dcam << inv_z, 0.0, -p_cam.x() * inv_z * inv_z, 0.0, inv_z,
        -p_cam.y() * inv_z * inv_z;
    jacobian.block<2, 3>(2 * i, TrackingState::kPos) = dh_dcam * a;
  }
}

// EKF 观测拒绝原因（E030 任务二诊断分类；NONE = 接受）。
enum class EkfRejectReason {
  NONE = 0,
  UNDISTORT,    // 角点反畸变失败（调用方统计）
  PROJECTION,   // 观测投影无效（角点在相机后方等）
  MATRIX,       // 创新协方差求逆失败（数值问题）
  GATE,         // 角点创新超 χ² 硬门控
};

// 诊断计数（随 [lesson04] 低频行打印，不逐帧刷屏）。
int ekf_attempts_ = 0;
int ekf_accepted_ = 0;
int ekf_rej_undistort_ = 0;
int ekf_rej_projection_ = 0;
int ekf_rej_matrix_ = 0;
int ekf_rej_gate_ = 0;

// EKF 测量更新（Joseph 形式 + 角点创新硬门控）。返回 false 表示本帧观测
// 未被接受（原因写入 *reason）——调用方必须保留预测状态，不得刷新任何
// 依赖"真实观测已进入滤波状态"的量（last_update/last_seen/fresh 等）。
bool ekf_update(TrackingState& state,
                const std::array<cv::Point2f, 4>& undistorted_corners,
                double plate_yaw, const Eigen::Quaterniond& q,
                const CameraCalibration& calibration,
                EkfRejectReason* reason = nullptr) {
  if (reason) *reason = EkfRejectReason::NONE;
  const double fx = calibration.matrix.at<double>(0, 0);
  const double fy = calibration.matrix.at<double>(1, 1);
  if (!(fx > 1e-6) || !(fy > 1e-6)) {
    if (reason) *reason = EkfRejectReason::MATRIX;
    return false;
  }
  Eigen::Matrix<double, 8, 1> z;
  for (std::size_t i = 0; i < 4; ++i) {
    z(2 * i) = undistorted_corners[i].x;
    z(2 * i + 1) = undistorted_corners[i].y;
  }
  Eigen::Matrix<double, 8, 1> h;
  Eigen::Matrix<double, 8, 9> jacobian;
  ekf_observation_model(state.x, plate_yaw, q, calibration, h, jacobian);
  if (!h.allFinite() || !jacobian.allFinite() || h.squaredNorm() <= 0.0) {
    if (reason) *reason = EkfRejectReason::PROJECTION;
    return false;
  }

  // R：像素噪声按坐标轴分别换算（E029 第 6 条）：R_x=(σpx/fx)²、
  // R_y=(σpx/fy)²，按四个角点构造八维对角。
  const double r_x = (kEkfPixelNoise / fx) * (kEkfPixelNoise / fx);
  const double r_y = (kEkfPixelNoise / fy) * (kEkfPixelNoise / fy);
  Eigen::Matrix<double, 8, 8> r = Eigen::Matrix<double, 8, 8>::Zero();
  for (std::size_t i = 0; i < 4; ++i) {
    r(2 * i, 2 * i) = r_x;
    r(2 * i + 1, 2 * i + 1) = r_y;
  }
  const Eigen::Matrix<double, 8, 8> s = jacobian * state.P * jacobian.transpose() + r;
  const Eigen::Matrix<double, 8, 8> s_inv = s.inverse();
  if (!s_inv.allFinite()) {
    if (reason) *reason = EkfRejectReason::MATRIX;
    return false;
  }

  const Eigen::Matrix<double, 8, 1> innovation = z - h;
  const double d2 = innovation.transpose() * s_inv * innovation;
  if (!std::isfinite(d2) || d2 > kEkfCornerGate) {
    if (reason) *reason = EkfRejectReason::GATE;
    return false;  // 坏帧：跳过更新
  }

  const Eigen::Matrix<double, 9, 8> k =
      state.P * jacobian.transpose() * s_inv;
  state.x += k * innovation;
  // Joseph 形式：保证对称半正定，抗数值漂移。
  const Eigen::Matrix<double, 9, 9> i_kh =
      Eigen::Matrix<double, 9, 9>::Identity() - k * jacobian;
  state.P = i_kh * state.P * i_kh.transpose() + k * r * k.transpose();
  state.P = 0.5 * (state.P + state.P.transpose());
  return true;
}

void initialize_filter(TrackingState& state, const Eigen::Vector3d& position,
                       const Eigen::Vector3d& velocity, double init_dt,
                       TimePoint timestamp) {
  state.initialized = true;
  state.x.head<3>() = position;
  state.x.segment<3>(3) = velocity;
  state.x.segment<3>(6).setZero();
  state.P.setZero();
  state.P.block<3, 3>(TrackingState::kPos, TrackingState::kPos) =
      kInitialPositionVariance * Eigen::Matrix3d::Identity();
  // E029 第 8 条：两帧差分速度 v0=(p1−p0)/dt 的协方差 = 2·σ_p²/dt²
  // （差分放大两次位置噪声），夹到 [kInitialVelocityVariance/100,
  // kInitialVelocityVariance]——不把差分结果当成无误差真值。
  const double p_v0 =
      std::clamp(2.0 * kInitDiffPositionVariance / (init_dt * init_dt),
                 0.01 * kInitialVelocityVariance, kInitialVelocityVariance);
  state.P.block<3, 3>(TrackingState::kVel, TrackingState::kVel) =
      p_v0 * Eigen::Matrix3d::Identity();
  state.P.block<3, 3>(TrackingState::kAcc, TrackingState::kAcc) =
      kInitialAccelerationVariance * Eigen::Matrix3d::Identity();
  state.last_update = timestamp;
}

// RM→CA 切换继承（E029：位置/速度/时间继承，无旋转状态——平移 EKF 不
// 估计旋转，RM 也永不从 EKF 重建/播种）。用上一帧 RM 输出快照播种 EKF，
// 协方差按播种口径放宽；预测框从播种状态连续生成，不跳变。
void seed_ekf_from_rm(TrackingState& state, TimePoint timestamp) {
  state.x.setZero();
  state.x.head<3>() = state.rm_last_position;
  state.x.segment<3>(3) = state.rm_last_velocity;
  state.P.setZero();
  state.P.block<3, 3>(TrackingState::kPos, TrackingState::kPos) =
      kSeedPositionVariance * Eigen::Matrix3d::Identity();
  state.P.block<3, 3>(TrackingState::kVel, TrackingState::kVel) =
      kSeedVelocityVariance * Eigen::Matrix3d::Identity();
  state.P.block<3, 3>(TrackingState::kAcc, TrackingState::kAcc) =
      kInitialAccelerationVariance * Eigen::Matrix3d::Identity();
  state.initialized = true;
  state.last_update = timestamp;
  state.has_previous = false;
  state.has_last_seen = true;
  state.last_seen = timestamp;
}

// ---------------- 旋转靶（RM）几何工具 ----------------
// 板 i 位置 p_i = c + r·u(theta + i·2π/N)（c/r/theta 由 rotation::Model
// 估计）；换板只改变槽位，统一车辆相位连续。

// RM 分支统一输出：整车状态全部由统一车辆相位模型给出（圆心/半径/相位/
// ω/α/不确定度），无第二个车辆估计器。position 取当前最正对枪口的板的
// **真实板心**——整车安装几何链（geom 角点均值，或默认矩形先验 + 该板
// 高度偏移），与 hit_solver/画面预测同一套几何，消除"预测中心/回退瞄准
// 与实际板面高度不一致"；velocity/acceleration 为 0——旋转板的线性
// 外推无意义，命中时刻预测由第五讲 hit_solver 承担。
std::optional<Target> vehicle_target(const rotation::Model& rm,
                                     const plate_geom::Model& plate_model,
                                     TimePoint timestamp, bool fresh) {
  if (!rm.predict_ok(timestamp)) return std::nullopt;
  Target target;
  target.has_vehicle = true;
  target.center = rm.center();
  target.center_velocity.setZero();  // 本阶段 RM 不含车心平移估计
  target.radius = rm.radius();
  target.yaw = rm.theta_at(timestamp);
  target.omega = rm.omega();
  target.plate_count = rm.plate_count();

  // 当前最正对枪口的板：k* = round((φ_shoot − θ)·N/2π)，φ_shoot 为枪口
  // （云台原点）指向车心的方位。
  const double phi_shoot = std::atan2(-target.center.y(), -target.center.x());
  const int slot = static_cast<int>(std::lround(
      wrap_pi(phi_shoot - target.yaw) * target.plate_count / (2.0 * kPi)));

  target.rm_valid = rm.valid();
  target.rm_residual = rm.residual_rms();
  target.rm_predict_ok = true;  // 上面 predict_ok(timestamp) 已通过
  target.rm_alpha = rm.alpha();
  target.rm_omega_sigma = rm.omega_sigma();
  target.rm_theta_sigma = rm.theta_sigma();
  target.rm_center_sigma = rm.center_sigma();
  target.rm_radius_sigma = rm.radius_sigma();
  // 每块物理板的高度偏移（随物理板身份，与位置预测/弹道同一套几何）。
  for (int i = 0; i < 4 && i < target.plate_count; ++i) {
    target.plate_z_offset[i] = rm.z_offset(i);
  }
  // 每块物理板的安装几何（车体坐标系角点，随板身份持久；预测框/
  // hit_solver/弹道命中判定共用）。
  plate_model.export_set(target.plate_geom, target.plate_count);

  // position = 最正对板的真实板心（整车安装几何链，lead=0 即当前时刻；
  // 与 hit_solver::plate_pose 完全同源，含安装高度/偏航偏移）。
  hit_solver::Input g_in;
  g_in.center = target.center;
  g_in.theta_now = target.yaw;
  g_in.omega = target.omega;
  g_in.alpha = target.rm_alpha;
  g_in.radius = target.radius;
  g_in.plate_count = target.plate_count;
  for (int i = 0; i < 8; ++i)
    g_in.plate_z_offset[i] = (i < 4) ? target.plate_z_offset[i] : 0.0;
  g_in.geom = target.plate_geom;
  target.position = hit_solver::plate_pose(g_in, 0.0, slot).position;
  target.velocity.setZero();
  target.acceleration.setZero();
  target.fresh_observation = fresh;
  return target;
}

// 整车模式的三板并行预测：每次整车状态更新后同时预测全部板（不再只
// 预测锁定板）。每板在预测时刻：整车安装几何外推 → 可见性（正反面/车
// 体遮挡，三维几何判定）→ 4 个三维角点经 世界→相机→内参 完整透视投影。
// 角点来自整车模型安装几何（plate_geom::Model 按物理板身份多帧估计；
// 未收敛时用默认矩形先验），与 hit_solver::plate_pose 同一套角点/同一
// 预测姿态——预测四边形随板姿态正确变形（侧对时透视缩短至接近一条线、
// 宽高比/梯形随朝向变化，不设人为最小宽度），不是当前检测框的平移复制，
// 检测观测只校正模型参数。相机位姿用当前帧 imu_q 近似（显示口径，不
// 影响三维瞄准）。主预测框（predicted_corners/center，画面橙色）取预测
// 时刻最正对枪口且可见的板；其余板存 plate_predictions（身份/轮廓/
// 可见性），由 main 按物理板身份统一显示。
void draw_vehicle_prediction(TrackingState& state, const Target& vt,
                             const Eigen::Quaterniond& q,
                             const CameraCalibration& calibration) {
  state.has_prediction = false;
  state.has_predicted_center = false;
  state.plate_predictions.fill(TrackingState::PlatePrediction{});
  // 统一预测时刻：有上一帧弹道解的命中时刻时，预测框与该时刻对齐
  // （与弹道/开火同一块板、同一命中时刻）；否则用配置的显示前瞻。
  double horizon = state.prediction_horizon;
  if (state.rm_aim_lead_s > 0.0 && std::isfinite(state.rm_aim_lead_s) &&
      state.rm_aim_lead_s < 1.5) {
    horizon = state.rm_aim_lead_s;
  }
  if (!std::isfinite(horizon) || horizon <= 0.0) horizon = 0.25;

  // 预测时刻最正对枪口（云台原点，近似）的板（与既有显示口径一致）。
  const double theta_pred =
      vt.yaw + vt.omega * horizon + 0.5 * vt.rm_alpha * horizon * horizon;
  const Eigen::Vector3d center_pred = vt.center + vt.center_velocity * horizon;
  const double phi_shoot = std::atan2(-center_pred.y(), -center_pred.x());
  const int most_facing = static_cast<int>(std::lround(
      wrap_pi(phi_shoot - theta_pred) * vt.plate_count / (2.0 * kPi)));

  // 与命中检查同一套几何：整车模型安装角点（或默认矩形先验）。
  hit_solver::Input g_in;
  g_in.center = vt.center;
  g_in.center_velocity = vt.center_velocity;
  g_in.theta_now = vt.yaw;
  g_in.omega = vt.omega;
  g_in.alpha = vt.rm_alpha;
  g_in.radius = vt.radius;
  g_in.plate_count = vt.plate_count;
  for (int i = 0; i < 8; ++i) g_in.plate_z_offset[i] =
      (i < 4) ? vt.plate_z_offset[i] : 0.0;
  g_in.geom = vt.plate_geom;

  // 观察者 = 世界系原点（云台原点；本讲义世界系即以云台原点为原点），
  // 可见性参考点 = 车心（lead 时刻，与角点同一外推口径）。
  const Eigen::Vector3d observer = Eigen::Vector3d::Zero();

  // 主预测框优先取弹道解的板槽位（与开火同一块板），可见且投影成功才
  // 采纳；否则退回最正对枪口的可见板。
  int preferred_slot =
      (state.rm_aim_slot >= 0 && state.rm_aim_slot < vt.plate_count)
          ? state.rm_aim_slot
          : -1;

  // 三板并行预测：每块物理板独立投影（身份 = 槽位，跨帧一致）。
  int best_slot = -1;
  double best_dev = 1e9;
  for (int slot = 0; slot < vt.plate_count && slot < 8; ++slot) {
    const hit_solver::PlatePose g = hit_solver::plate_pose(g_in, horizon, slot);
    auto& pp = state.plate_predictions[slot];
    pp.slot = slot;
    pp.visibility = plate_geom::visibility_of(g.corners, observer, center_pred);
    // 4 角点完整透视投影（角点序与检测一致：左上/右上/右下/左下）。
    std::array<cv::Point2f, 4> pixels{};
    bool all_ok = true;
    for (std::size_t i = 0; i < 4; ++i) {
      const Eigen::Vector3d cam = world_to_camera(g.corners[i], q, calibration);
      if (!(cam.z() > 0.05)) {
        all_ok = false;
        break;
      }
      pixels[i] = project_camera_point(cam, calibration);
      if (!std::isfinite(pixels[i].x) || !std::isfinite(pixels[i].y)) {
        all_ok = false;
        break;
      }
    }
    if (all_ok) {
      pp.corners = pixels;
      pp.has = true;
      const Eigen::Vector3d center_cam =
          world_to_camera(g.position, q, calibration);
      if (center_cam.z() > 0.05) {
        const cv::Point2f cp = project_camera_point(center_cam, calibration);
        if (std::isfinite(cp.x) && std::isfinite(cp.y)) {
          pp.center = cp;
          pp.has_center = true;
        }
      }
    }
    // 主预测框候选：弹道解的板槽位优先（可见且投影成功），否则取可见
    // 板中最正对枪口者。
    if (pp.has && pp.visibility == plate_geom::Visibility::VISIBLE) {
      double dev = std::abs(wrap_pi(slot - most_facing));
      if (slot == preferred_slot) dev -= 10.0;  // 与开火同一块板：大幅优先
      if (dev < best_dev) {
        best_dev = dev;
        best_slot = slot;
      }
    }
  }

  if (best_slot < 0) return;
  state.predicted_corners = state.plate_predictions[best_slot].corners;
  state.has_prediction = true;
  if (state.plate_predictions[best_slot].has_center) {
    state.predicted_center = state.plate_predictions[best_slot].center;
    state.has_predicted_center = true;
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
  const StateCovariance f = transition_matrix(prediction_dt);
  const StateCovariance p_pred =
      f * state.P * f.transpose() + process_noise(prediction_dt);
  const Eigen::Matrix3d s =
      p_pred.block<3, 3>(TrackingState::kPos, TrackingState::kPos) +
      kAssociationPositionVariance * Eigen::Matrix3d::Identity();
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

// 没有可用观测时的统一处理：可视化立即失效，超时则重置滤波器。
void mark_missed(TrackingState& state, TimePoint timestamp) {
  state.has_prediction = false;
  state.has_prediction_error = false;
  state.has_reprojection_error = false;
  state.has_pose = false;
  state.plate_predictions.fill(TrackingState::PlatePrediction{});
  state.pending_predictions.clear();
  if (state.has_last_seen &&
      seconds_between(timestamp, state.last_seen) > kLostTimeout) {
    state.reset();
  }
}

// 短暂丢检时把滤波器状态外推到当前时刻继续输出（提高 FIRE 占空比）；
// 超过 kLostTimeout 后滤波器已重置，返回 nullopt。
std::optional<Target> hold_target(TrackingState& state, TimePoint timestamp) {
  if (!state.initialized || !state.has_last_seen) return std::nullopt;
  if (seconds_between(timestamp, state.last_seen) > kLostTimeout) {
    return std::nullopt;
  }
  const double dt =
      std::clamp(seconds_between(timestamp, state.last_update), 0.0, kMaxDt);
  if (dt > 0.0) ekf_predict(state, dt);
  state.last_update = timestamp;
  Target target;
  target.position = state.x.head<3>();
  target.velocity = state.x.segment<3>(3);
  target.acceleration = state.x.segment<3>(6);
  // CA 帧透传 RM 自身角速度/有效性（E030：第五讲判别"旋转中但 RM 失效"）。
  target.omega = state.rotation.valid() ? state.rotation.omega() : 0.0;
  target.rm_valid = state.rotation.valid();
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
            << " init_rej=" << ca_init_rejections_
            << " ekf(att=" << ekf_attempts_ << " acc=" << ekf_accepted_
            << " rej=" << ekf_rej_undistort_ + ekf_rej_projection_ +
                               ekf_rej_matrix_ + ekf_rej_gate_
            << " gate=" << ekf_rej_gate_ << " proj=" << ekf_rej_projection_
            << " mat=" << ekf_rej_matrix_ << " und=" << ekf_rej_undistort_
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

void print_rm_debug(const rotation::Model& rm, const TrackingState& state) {
  static int counter = 0;
  if (++counter % 30 != 0) return;
  std::cout << std::fixed << std::setprecision(3)
            << "[lesson04-rm] valid=" << (rm.valid() ? 1 : 0)
            << " fail=" << rm.fail_reason()
            << " center=(" << rm.center().x() << ", " << rm.center().y()
            << ", " << rm.center().z() << ")"
            << " r=" << rm.radius()
            << " theta=" << rm.theta_now() * 180.0 / kPi << "deg"
            << " omega=" << rm.omega() << "rad/s"
            << " omega_sigma=" << rm.omega_sigma() << "rad/s"
            << " alpha=" << rm.alpha() << "rad/s^2"
            << " hold=" << rm.hold_seconds() << "s"
            << " data_age=" << rm.data_age_s(rm.ref_time()) << "s"
            << " reanchors=" << rm.reanchor_count();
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

}  // namespace

// 第四讲：位姿、坐标与基础跟踪（CA/RM 双模型预测框架）。
//
// CA：平移 EKF（9 维：位置/速度/加速度，世界系），静止/平移共用同一
//     滤波器，不估计旋转角度/角速度；观测 = 检测器原始图像四角（去
//     畸变），矩形模型 + 当前帧 PnP 朝向（外部姿态输入）+ 相机内参 +
//     位姿链的透视投影非线性观测 + 位置雅可比。
// RM：整车统一相位模型（rotation::Model），负责旋转目标（旋转预测
//     100% 来自 RM，EKF 不参与）；两个模型独立维护状态、互不写入。
// 模型选择器只依据 RM 自身角速度（rotation::Model::omega()）+ 迟滞
// 决定输出走哪个分支；RM→CA 切换时用 RM 输出快照播种 EKF（位置/速度/
// 时间继承，预测框不跳变），RM 永不从 EKF 重建/播种。
// 丢失时的 hold 由所在分支各自承担（RM 外推 / EKF 有限外推，超
// kLostTimeout 即重置，不允许无限延长预测有效期）。
// 输入：armors（第三讲检测输出）、timestamp（图像时刻）、imu_q（图像
// 时刻姿态四元数）、calibration、state（跨帧状态，原地更新）。
// 输出：std::optional<Target>——position/velocity 为 IMU 稳定系中相对
// 云台原点的目标向量与速度（m、m/s；世界系 x 前 / y 左 / z 上）。
// 无有效观测或跟踪未建立时返回 std::nullopt。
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
  //    姿态多解筛选使用同一已关联目标的历史朝向（E030 任务三：
  //    last_plate_yaw 仅在 EKF 真正接受观测后刷新，即同一目标历史；
  //    尚未建立历史时不带先验，按重投影误差选择）。
  std::vector<Observation> observations;
  observations.reserve(armors.size());
  const bool has_yaw_history = state.initialized && state.has_last_seen;
  for (const Armor& armor : armors) {
    if (auto observation =
            observe_armor(armor, q, calibration, state.last_plate_yaw,
                          has_yaw_history)) {
      observations.push_back(*observation);
    }
  }

  // 1.5 RM 整车统一相位模型：吃本帧全部观测（槽位关联在模型内部），
  //     与单板 CA 完全独立、互不写入。模型选择器按整车 |ω| + 迟滞选择
  //     输出分支；rm_ready = 模型可做有界预测，是进入/保持 RM 的必要
  //     条件（过期即退回 CA）。板数 N 由车辆模型配置读入。
  state.rotation.set_plate_count(kPlateCount);
  // 换靶/重置代际变化 → 物理板身份作废：清空随板安装几何。
  // 模型重置事件日志（仅事件时打印，原因=持续失配/手动 reset）。
  if (state.rotation_generation != state.rotation.generation()) {
    const bool first = state.rotation_generation < 0;
    state.rotation_generation = state.rotation.generation();
    if (!first) {
      std::cout << "[rm-life] REINITIALIZING gen=" << state.rotation_generation
                << " reason="
                << (state.rotation.last_reanchor_reason() ==
                            rotation::Model::ReanchorReason::MISMATCH
                        ? "mismatch"
                        : "reset")
                << " reanchors=" << state.rotation.reanchor_count() << "\n";
    }
    state.plate_geom.reset();
  }
  for (const Observation& o : observations) {
    const int slot = state.rotation.add(o.p_world.x(), o.p_world.y(),
                                        o.p_world.z(), o.world_yaw, timestamp);
    // 槽位关联被接受的观测 → 反变换到车体坐标系，校正该物理板的安装
    // 几何（检测只校正模型参数；拒帧/丢检/换板都不重置）。
    if (slot >= 0) {
      state.plate_geom.update(slot, o.corners_world.data(),
                              state.rotation.center(),
                              state.rotation.theta_at(timestamp), kPlateCount);
    }
  }
  // ---- 整车模型生命周期（状态由模型导出；转换时才记录日志）----
  {
    const auto life_name = [](TrackingState::RmLifecycle s) -> const char* {
      switch (s) {
        case TrackingState::RmLifecycle::INITIALIZING: return "INITIALIZING";
        case TrackingState::RmLifecycle::TRACKING: return "TRACKING";
        case TrackingState::RmLifecycle::COASTING: return "COASTING";
        case TrackingState::RmLifecycle::REINITIALIZING: return "REINITIALIZING";
      }
      return "?";
    };
    const TrackingState::RmLifecycle prev_life = state.rm_lifecycle;
    TrackingState::RmLifecycle next_life;
    if (!state.rotation.valid()) {
      next_life = TrackingState::RmLifecycle::INITIALIZING;
    } else if (state.rotation.data_age_s(timestamp) > rotation::kCoastEnterS) {
      next_life = TrackingState::RmLifecycle::COASTING;
    } else {
      next_life = TrackingState::RmLifecycle::TRACKING;
    }
    if (next_life != prev_life) {
      std::cout << "[rm-life] " << life_name(prev_life) << " -> "
                << life_name(next_life)
                << " data_age=" << state.rotation.data_age_s(timestamp) << "s"
                << " reanchors=" << state.rotation.reanchor_count() << "\n";
    }
    state.rm_lifecycle = next_life;
  }
  // ---- 模型切换（E029）：只依据 RM 统一相位模型自身角速度 ----
  // 平移 EKF 不估计旋转角速度；模型选择器需要角速度时只读取
  // rotation::Model::omega()。rm_ready（可做有界预测）仍是进入/保持 RM
  // 的必要条件。|ω| 幅值判定 + 进入/退出不同阈值（kHighOmega/kLowOmega
  // 迟滞）+ 连续确认逻辑全部沿用，EKF 不参与旋转判定。
  state.model_selector.update(state.rotation.omega(),
                              state.rotation.predict_ok(timestamp));
  const bool rm_mode =
      state.model_selector.mode() == training::model_selector::Mode::RM;
  // RM→CA 切换继承：用上一帧 RM 输出快照播种 EKF（位置/切向速度/时间
  // 继承，预测框连续不跳变；无旋转状态）。CA→RM 方向无需播种：旋转模型
  // 全程并行运行、状态本就连续；输出连续由"最正对板"选取与第五讲
  // Blender 承担。RM 永不从 EKF 重建/播种。
  if (!rm_mode && state.rm_mode_prev && state.rm_last_has) {
    seed_ekf_from_rm(state, timestamp);
  }
  state.rm_mode_prev = rm_mode;

  // CA/RM 两个独立预测分支：RM 模式才输出整车状态；CA 模式直接使用 CA
  // 输出，旋转模型不参与、不污染 CA 路径。瞄准层的接管平滑（λ 迟滞 +
  // 指令限速）由第五讲 takeover::Blender 承担。
  // RM 分支统一输出：整车状态唯一由旋转模型给出；position 为当前最正对
  // 枪口的板，保证 CA↔RM 切换时目标身份连续。
  const auto rm_target = [&](bool fresh) -> std::optional<Target> {
    return vehicle_target(state.rotation, state.plate_geom, timestamp, fresh);
  };
  // RM 输出快照（RM→CA 切换继承用）：最正对板的位置/切向速度，每帧 RM
  // 输出时刷新。平移 EKF 无旋转状态——不记录朝向/角速度（E029）。
  const auto snapshot_rm = [&](const Target& vt) {
    state.rm_last_has = true;
    state.rm_last_position = vt.position;
    // 切向速度：v = ω·ẑ×(p−C)。
    const Eigen::Vector3d rel = vt.position - vt.center;
    state.rm_last_velocity =
        vt.omega * Eigen::Vector3d(-rel.y(), rel.x(), 0.0);
  };
  if (observations.empty()) {
    mark_missed(state, timestamp);
    if (rm_mode) {
      if (auto vt = rm_target(false)) {
        snapshot_rm(*vt);
        // 无观测帧：整车状态外推 hold，三板并行预测照常更新。
        draw_vehicle_prediction(state, *vt, q, calibration);
        return vt;  // 无观测帧：RM 外推 hold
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
      if (auto vt = rm_target(true)) {
        snapshot_rm(*vt);
        draw_vehicle_prediction(state, *vt, q, calibration);
        return vt;  // 有新观测但 CA 门控拒绝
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

    // 第二帧：两帧位置差作为初始速度，初始化 EKF。
    const Eigen::Vector3d initial_velocity =
        (observation.p_world - state.previous_position) / dt;
    // 初始化速度物理上界门：跨物体配对产生的位置跳变会使 v0 超物理上限，
    // 判定两帧不是同一目标，退回第一帧重新等配对。
    if (initial_velocity.norm() > kCaInitMaxSpeed) {
      ++ca_init_rejections_;
      state.previous_position = observation.p_world;
      state.previous_time = timestamp;
      state.has_last_seen = true;
      state.last_seen = timestamp;
      return std::nullopt;
    }
    // 第二帧：两帧位置差作为初始速度，初始化 EKF。速度协方差按差分
    // 口径设置（见 initialize_filter，E029 第 8 条）。
    initialize_filter(state, observation.p_world, initial_velocity, dt,
                      timestamp);
    state.has_previous = false;
    state.has_last_seen = true;
    state.last_seen = timestamp;
    state.last_plate_yaw = observation.world_yaw;  // 板朝向外部输入（预测框/观测模型）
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

  // 4. 后续帧：先预测到当前时刻，再用角点观测做 EKF 非线性更新。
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

  ekf_predict(state, dt);
  // E030 任务二：EKF 是否真正接受本帧观测——区分"检测到装甲板 / PnP
  // 成功 / 数据关联成功 / EKF 接受更新"四个层级；只有 EKF 接受后才允许
  // 刷新 last_update/last_seen/has_last_seen/last_plate_yaw 与
  // fresh_observation。拒绝时保留预测状态，按丢失口径走（超时仍会重置，
  // 不允许无限延长预测有效期）。
  bool ekf_accepted = false;
  {
    std::array<cv::Point2f, 4> undistorted{};
    if (!undistort_corners(observation.corners, calibration, undistorted)) {
      ++ekf_rej_undistort_;
    } else {
      ++ekf_attempts_;
      EkfRejectReason reason = EkfRejectReason::NONE;
      ekf_accepted =
          ekf_update(state, undistorted, observation.world_yaw, q,
                     calibration, &reason);
      if (ekf_accepted) {
        ++ekf_accepted_;
      } else if (reason == EkfRejectReason::PROJECTION) {
        ++ekf_rej_projection_;
      } else if (reason == EkfRejectReason::MATRIX) {
        ++ekf_rej_matrix_;
      } else if (reason == EkfRejectReason::GATE) {
        ++ekf_rej_gate_;
      }
    }
  }
  if (!ekf_accepted) {
    // 观测被拒：不伪造成功更新。RM 分支照常输出（RM 已吃本帧观测）；
    // CA 分支按丢失口径外推，超时重置。
    mark_missed(state, timestamp);
    if (rm_mode) {
      if (auto vt = rm_target(true)) {
        snapshot_rm(*vt);
        draw_vehicle_prediction(state, *vt, q, calibration);
        return vt;
      }
    }
    return hold_target(state, timestamp);
  }
  state.last_update = timestamp;
  state.has_last_seen = true;
  state.last_seen = timestamp;
  state.last_plate_yaw = observation.world_yaw;  // 板朝向外部输入（预测框口径）

  Target target;
  target.position = state.x.head<3>();
  target.velocity = state.x.segment<3>(3);
  target.acceleration = state.x.segment<3>(6);
  // CA 帧透传 RM 自身角速度/有效性（供第五讲判别"旋转中但 RM 失效"，
  // 静止/平移目标 RM 未收敛时恒为 0/false，不影响 CA 路径）。
  target.omega = state.rotation.valid() ? state.rotation.omega() : 0.0;
  target.rm_valid = state.rotation.valid();
  target.fresh_observation = true;  // 仅 EKF 真正接受后

  // 4.5 RM 分支接管输出（预测框换用整车预测）；CA 分支保持 CA 输出。
  if (rm_mode) {
    if (auto vt = rm_target(true)) {
      snapshot_rm(*vt);
      draw_vehicle_prediction(state, *vt, q, calibration);
      if (kDebugPrint) print_rm_debug(state.rotation, state);
      return vt;
    }
  }

  // 5. n ms 预测：p_pred = p_now + v * n + ½a·n²，必须在世界系做。
  // n 默认 250 ms，由 TrackingState::prediction_horizon 提供，可运行时修改。
  // E029：预测框 = 矩形模型在预测位置 + 当前帧 PnP 朝向（外部输入，平移
  // 目标板朝向近恒定；漏检 hold 沿用 last_plate_yaw）下的完整透视投影
  // （世界角点 → 相机 → 内参含畸变），不用"检测角点 + 像素平移"。图像
  // 四边形随观察角度自然呈梯形，不强行拉成矩形。
  state.has_prediction = false;
  state.plate_predictions.fill(TrackingState::PlatePrediction{});
  double horizon = state.prediction_horizon;
  if (!std::isfinite(horizon) || horizon <= 0.0) horizon = 0.25;
  const Eigen::Vector3d predicted_position =
      target.position + target.velocity * horizon +
      0.5 * target.acceleration * horizon * horizon;
  const double predicted_yaw = state.last_plate_yaw;
  if (predicted_position.allFinite() && std::isfinite(predicted_yaw)) {
    const auto predicted_corners_world =
        corners_world(predicted_position, predicted_yaw);
    std::array<cv::Point2f, 4> pixels{};
    bool all_ok = true;
    for (std::size_t i = 0; i < 4; ++i) {
      const Eigen::Vector3d cam =
          world_to_camera(predicted_corners_world[i], q, calibration);
      if (!(cam.z() > 0.05)) {
        all_ok = false;
        break;
      }
      pixels[i] = project_camera_point(cam, calibration);
      if (!std::isfinite(pixels[i].x) || !std::isfinite(pixels[i].y)) {
        all_ok = false;
        break;
      }
    }
    if (all_ok) {
      state.predicted_corners = pixels;
      state.has_prediction = true;
      state.pending_predictions.push_back(
          TrackingState::PendingPrediction{
              timestamp +
                  std::chrono::duration_cast<TimePoint::duration>(
                      std::chrono::duration<double>(horizon)),
              predicted_position});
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
