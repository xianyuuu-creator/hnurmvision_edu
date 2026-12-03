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
// CA 两帧初始化的速度物理上界（训练靶峰值 0.79 m/s × 1.5），用于拒绝
// 跨物体配对。
constexpr double kCaInitMaxSpeed = 1.2;      // m/s
constexpr double kMahalanobisGate = 11.34;   // 3 自由度卡方 99%，硬门控

// 卡尔曼参数。CA 模型：过程噪声由“加加速度”刻画，R 由 PnP 位置噪声刻画。
constexpr double kProcessJerkVariance = 0.2;           // m^2/s^5
constexpr double kMeasurementVariance = 0.008 * 0.008; // m^2，PnP 位置噪声约 2~8 mm
constexpr double kInitialPositionVariance = 0.10 * 0.10;  // m^2
constexpr double kInitialVelocityVariance = 1.0 * 1.0;    // (m/s)^2
constexpr double kInitialAccelerationVariance = 3.0 * 3.0;  // (m/s^2)^2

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
  // PnP 位姿下的 4 角点世界坐标（左上/右上/右下/左下，与检测角点序
  // 一致），供整车模型安装几何估计（反变换到车体坐标系）。
  std::array<Eigen::Vector3d, 4> corners_world{};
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

  // 板外法线的水平朝向角（世界系）；可见板的外法线指向相机一侧，否则取反。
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

  // 4 角点世界坐标（与板中心同一变换链，PnP 位姿下的板几何观测），
  // 供整车模型安装几何估计（检测只校正模型参数，不替换预测几何）。
  {
    Eigen::Matrix3d rot_cam;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) rot_cam(r, c) = rotation.at<double>(r, c);
    const auto to_world = [&](const Eigen::Vector3d& p_cam_local) {
      const Eigen::Vector3d p_g =
          calibration.camera_to_gimbal * p_cam_local +
          calibration.camera_to_gimbal_translation;
      return map_to_world() * (q * (gimbal_to_model() * p_g));
    };
    for (std::size_t i = 0; i < armor_object_points().size() && i < 4; ++i) {
      const cv::Point3f& obj = armor_object_points()[i];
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

// ---------------- 旋转靶（RM）几何工具 ----------------
// 板 i 位置 p_i = c + r·u(theta + i·2π/N)（c/r/theta 由 rotation::Model
// 估计）；换板只改变槽位，统一车辆相位连续。
double wrap_pi(double angle) { return std::remainder(angle, 2.0 * kPi); }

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
// CA：单板卡尔曼滤波（9 维），负责静止/平移目标的单板运动预测。
// RM：整车统一相位模型（rotation::Model），负责旋转目标；两个模型
// 独立维护状态、互不写入。模型选择器（|ω| + 迟滞）决定输出走哪个
// 分支；丢失时的 hold 由所在分支各自承担（RM 外推 / CA 外推）。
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
  std::vector<Observation> observations;
  observations.reserve(armors.size());
  for (const Armor& armor : armors) {
    if (auto observation = observe_armor(armor, q, calibration)) {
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
  state.model_selector.update(state.rotation.omega(),
                              state.rotation.predict_ok(timestamp));

  // CA/RM 两个独立预测分支：RM 模式才输出整车状态；CA 模式直接使用 CA
  // 输出，旋转模型不参与、不污染 CA 路径。瞄准层的接管平滑（λ 迟滞 +
  // 指令限速）由第五讲 takeover::Blender 承担。
  const bool rm_mode =
      state.model_selector.mode() == training::model_selector::Mode::RM;
  // RM 分支统一输出：整车状态唯一由旋转模型给出；position 为当前最正对
  // 枪口的板，保证 CA↔RM 切换时目标身份连续。
  const auto rm_target = [&](bool fresh) -> std::optional<Target> {
    return vehicle_target(state.rotation, state.plate_geom, timestamp, fresh);
  };
  if (observations.empty()) {
    mark_missed(state, timestamp);
    if (rm_mode) {
      if (auto vt = rm_target(false)) {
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

    // 第二帧：两帧位置差作为初始速度，初始化卡尔曼滤波器。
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

  // 4.5 RM 分支接管输出（预测框换用整车预测）；CA 分支保持 CA 输出。
  if (rm_mode) {
    if (auto vt = rm_target(true)) {
      draw_vehicle_prediction(state, *vt, q, calibration);
      if (kDebugPrint) print_rm_debug(state.rotation, state);
      return vt;
    }
  }

  // 5. n ms 预测：p_pred = p_now + v * n，必须在世界系做。
  // n 默认 250 ms，由 TrackingState::prediction_horizon 提供，可运行时修改。
  state.has_prediction = false;
  state.plate_predictions.fill(TrackingState::PlatePrediction{});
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
