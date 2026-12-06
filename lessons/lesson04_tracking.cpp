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
#include <utility>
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

// RM 快速退出（换靶检测）：RM 模式下有观测到达、但模型距最近一次被
// 接受样本超过该时长（数据仍在却持续失配）即判定换靶（旋转→静止/平移），
// 立即退出 RM 并清理 RM 状态——不等模型内部 kReanchorMismatchS=1.2 s 的
// 重锚，那期间旧相位/ω 继续外推输出（预测框/目标位置/瞄准/开火全部沿用
// 旧旋转轨迹）。口径对齐 rotation::kCoastEnterS（模型自身的"开始滑行"
// 线）；无观测帧不触发（漏检/背面仍走 COASTING 恢复，E023 口径不变）。
constexpr double kRmExitRejectS = 0.4;  // s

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

// ---- 车辆中心 6 维恒速度 KF（整车平移与旋转解耦）----
// 状态 X = [Cx, Cy, Cz, Vx, Vy, Vz]ᵀ（世界系，m、m/s）。状态转移用实际帧
// 间隔：F = [[I, dt·I],[0, I]]；过程噪声取加速度噪声 σ_a 的 CV 口径。
// 观测 = 各板观测位置经旋转模型统一相位/板身份/安装几何反解出的车辆
// 中心：C_obs,i = P_obs,i − R_z(θ)q_i，q_i = 板 i 车体系安装偏移
// （plate_geom 角点均值；未估计时默认 r·u(i·2π/N) + 板高偏移）。
// 同一帧多块有效板：逐候选马氏门剔除明显异常 → 坐标中位数鲁棒融合 →
// 单帧只更新一次（禁止同帧重复更新）；融合后创新仍超门则整帧弃用
// （保留预测状态）。初始化（首个反解中心，速度 0 大方差）、换靶
// （generation 变化重置，速度不带入新目标）、时间断链（dt 异常重置）、
// 丢失恢复（无观测仅预测，中心随 RM COASTING 外推）都按此口径处理。
constexpr double kCenterAccelNoise = 0.6;      // m/s²，CV 过程噪声 σ_a
constexpr double kCenterObsSigma = 0.03;       // m，单板反解中心观测噪声 σ
constexpr double kCenterInitPosSigma = 0.15;   // m，初始化位置不确定度
constexpr double kCenterInitVelSigma = 0.5;    // m/s，初始化速度不确定度
constexpr double kCenterInnovationGate = 11.34;  // χ²(3, 0.99)，中心创新硬门控
// 自举补偿中心的 EMA 增益：跟踪整车平移（0.79 m/s 峰值），低通单板
// 可见时补偿中心在圆周上的跳动。
constexpr double kBootstrapEmaGain = 0.3;

struct CenterTracker {
  static constexpr int kDim = 6;
  using Mat = Eigen::Matrix<double, kDim, kDim>;
  using Vec = Eigen::Matrix<double, kDim, 1>;

  bool initialized = false;
  Vec x = Vec::Zero();
  Mat P = Mat::Identity();
  TimePoint last_update{};
  // KF 未初始化时的补偿中心：观测位置经**法线种子**反解车心的 EMA
  // （C = p − r₀·u(yaw)，板外法线指向远离车心一侧；与旋转模型内部
  // 种子同口径）。单板可见时观测位置均值≈板位置（不是车心），EMA 只会
  // 追着板转/平移；法线种子直接估车心，旋转+平移自举期同样收敛。
  Eigen::Vector3d bootstrap = Eigen::Vector3d::Zero();
  bool has_bootstrap = false;
  // 窗口样本当前所用补偿中心（advance 维护；补偿中心变化时把旋转模型
  // 已存样本整体平移进新坐标系，新旧样本不混簇）。
  Eigen::Vector3d last_comp_ = Eigen::Vector3d::Zero();
  bool has_last_comp_ = false;

  Eigen::Vector3d center() const { return x.head<3>(); }
  Eigen::Vector3d velocity() const { return x.segment<3>(3); }
  // 车心输出口径：KF 未初始化时回退自举中心（速度 0）。
  Eigen::Vector3d center_estimate() const {
    return initialized ? center()
                       : (has_bootstrap
                              ? bootstrap
                              : (has_last_comp_ ? last_comp_
                                                : Eigen::Vector3d::Zero()));
  }
  Eigen::Vector3d velocity_estimate() const {
    return initialized ? velocity() : Eigen::Vector3d::Zero();
  }

  void reset() {
    initialized = false;
    x.setZero();
    P.setIdentity();
    last_update = TimePoint{};
    has_bootstrap = false;
    bootstrap.setZero();
  }

  // 换靶/重锚软重置：速度清零（不带入新目标）+ 位置不确定度放宽，但
  // 保留中心位置连续——全量 reset 会让补偿中心跳变：旋转模型窗口里的
  // 旧样本被打进混簇坐标系（引发连环重锚），且第五讲接管证据的中心
  // 跳变门会判证据崩溃（λ 清零、开火塌掉）。新目标的反解中心经放宽的
  // 门控快速重新锁定；未初始化时无事可做。
  void soft_reset() {
    if (!initialized) return;
    x.segment<3>(3).setZero();
    const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
    P.setZero();
    P.block<3, 3>(0, 0) = 0.3 * 0.3 * i;
    P.block<3, 3>(3, 3) = kCenterInitVelSigma * kCenterInitVelSigma * i;
  }

  static Mat transition(double dt) {
    Mat f = Mat::Identity();
    f.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
    return f;
  }

  static Mat process_noise(double dt) {
    const double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    const double a = kCenterAccelNoise * kCenterAccelNoise;
    const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
    Mat q = Mat::Zero();
    q.block<3, 3>(0, 0) = (a * dt4 / 4.0) * i;
    q.block<3, 3>(0, 3) = (a * dt3 / 2.0) * i;
    q.block<3, 3>(3, 0) = (a * dt3 / 2.0) * i;
    q.block<3, 3>(3, 3) = (a * dt2) * i;
    return q;
  }

  void predict(double dt) {
    const Mat f = transition(dt);
    x = f * x;
    P = f * P * f.transpose() + process_noise(dt);
    P = 0.5 * (P + P.transpose());
  }

  // 每帧开始调用一次：把状态推进到当前时刻并返回本帧的观测补偿中心
  // （预测中心，或 KF 未初始化时的自举中心）。时间断链（倒退/超
  // kMaxDt）即重置——与 CA EKF 的 kMaxDt 口径一致。补偿中心发生变化
  // （KF 初始化/更新/重置、自举中心建立）时，把旋转模型已存样本整体
  // 平移进新坐标系——相位 θ 是旋转相位，不随坐标系平移变化。
  Eigen::Vector3d advance(TimePoint t, const std::vector<Observation>& obs,
                          rotation::Model& rm) {
    if (initialized) {
      const double dt = seconds_between(t, last_update);
      if (!(dt >= 0.0) || dt > kMaxDt) {
        reset();
      } else {
        if (dt > 0.0) predict(dt);
        last_update = t;
      }
    }
    if (!initialized && !obs.empty()) {
      // 法线种子反解车心：C_i = p_i − r₀·u(yaw_i)（r₀ = 设备半径）。
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (const Observation& o : obs) {
        mean += o.p_world -
                rotation::kDefaultRadius *
                    Eigen::Vector3d(std::cos(o.world_yaw), std::sin(o.world_yaw),
                                    0.0);
      }
      mean /= static_cast<double>(obs.size());
      bootstrap = has_bootstrap
                      ? (1.0 - kBootstrapEmaGain) * bootstrap +
                            kBootstrapEmaGain * mean
                      : mean;  // 初帧整步，之后 EMA 跟踪整车平移
      has_bootstrap = true;
    }
    const Eigen::Vector3d comp = center_estimate();
    if (has_last_comp_ && (comp - last_comp_).norm() > 1e-9) {
      // 旧样本坐标系 p−C_old → p−C_new：整体平移 comp_old − comp_new。
      const Eigen::Vector3d shift = last_comp_ - comp;
      if (shift.norm() > 0.3) {  // 诊断：大跳变事件（限次）
        static int diag_count = 0;
        if (diag_count < 8) {
          ++diag_count;
          std::cout << "[ckf-shift] old=(" << last_comp_.x() << ", "
                    << last_comp_.y() << ", " << last_comp_.z() << ") new=("
                    << comp.x() << ", " << comp.y() << ", " << comp.z()
                    << ") shift=(" << shift.x() << ", " << shift.y() << ", "
                    << shift.z() << ") init=" << initialized << "\n";
        }
      }
      rm.shift_samples(shift);
    }
    last_comp_ = comp;
    has_last_comp_ = true;
    return comp;
  }

  void initialize(const Eigen::Vector3d& c, TimePoint t) {
    x.setZero();
    x.head<3>() = c;
    P.setZero();
    const Eigen::Matrix3d i = Eigen::Matrix3d::Identity();
    P.block<3, 3>(0, 0) = kCenterInitPosSigma * kCenterInitPosSigma * i;
    P.block<3, 3>(3, 3) = kCenterInitVelSigma * kCenterInitVelSigma * i;
    initialized = true;
    last_update = t;
  }

  // 单次 3 维中心观测更新（H = [I 0]，Joseph 形式）。创新超 χ²(3,0.99)
  // 门即弃帧（预测状态保留），返回 false。
  bool update(const Eigen::Vector3d& z, const Eigen::Matrix3d& r) {
    Eigen::Matrix<double, 3, kDim> h = Eigen::Matrix<double, 3, kDim>::Zero();
    h.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d s = P.block<3, 3>(0, 0) + r;
    const Eigen::Matrix3d s_inv = s.inverse();
    if (!s_inv.allFinite()) return false;
    const Eigen::Vector3d innovation = z - center();
    const double d2 = innovation.transpose() * s_inv * innovation;
    if (!std::isfinite(d2) || d2 > kCenterInnovationGate) return false;
    const Eigen::Matrix<double, kDim, 3> k = P * h.transpose() * s_inv;
    x += k * innovation;
    const Mat i_kh = Mat::Identity() - k * h;
    P = i_kh * P * i_kh.transpose() + k * r * k.transpose();
    P = 0.5 * (P + P.transpose());
    return true;
  }
};

// 实例：整个程序只有一个跟踪器（main 持单一 TrackingState）。
CenterTracker g_center_tracker;

// 反解 + 鲁棒融合 + 单帧一次更新（解耦观测链）。
// entries = 本帧被旋转模型槽位关联接受的 (观测, 槽位)；θ 为该时刻统一
// 相位。KF 未初始化时用中位数直接初始化（速度 0，方差放宽）；否则逐
// 候选门控剔除异常 → 中位数融合 → 单次更新。
void center_update_from_plates(CenterTracker& tracker,
                               const std::vector<std::pair<const Observation*, int>>& entries,
                               double theta, const rotation::Model& rm,
                               const plate_geom::Model& pg, TimePoint t) {
  if (entries.empty()) return;
  const double slot_step = 2.0 * kPi / rm.plate_count();
  const double cos_theta = std::cos(theta), sin_theta = std::sin(theta);
  std::vector<Eigen::Vector3d> c_obs;
  c_obs.reserve(entries.size());
  for (const auto& [obs, slot] : entries) {
    // q_i：板 i 车体系安装偏移。安装几何仅在**高置信度（trusted）**且
    // 水平模长与设备半径一致时使用；否则用默认先验 r0·u(i·2π/N) + 板
    // 高偏移。r0 用设备常数 kDefaultRadius 而非圆拟合半径估计——拟合
    // 半径与补偿中心互相锁定成漂移环（半径低估 → 反解中心偏向板侧 →
    // 圆门剔除远侧样本 → 半径更低），固定半径打断该环。
    const double r0 = rotation::kDefaultRadius;
    Eigen::Vector3d q = Eigen::Vector3d::Zero();
    if (pg.trusted(slot)) {
      const Eigen::Vector3d* corners = pg.corners(slot);
      q = 0.25 * (corners[0] + corners[1] + corners[2] + corners[3]);
    }
    const double q_h = std::hypot(q.x(), q.y());
    if (q_h < r0 - rotation::kGeomRadiusTol ||
        q_h > r0 + rotation::kGeomRadiusTol) {
      q = Eigen::Vector3d(r0 * std::cos(slot * slot_step),
                          r0 * std::sin(slot * slot_step), rm.z_offset(slot));
    }
    // R_z(θ)·q（车体系 → 世界系水平旋转，z 不变）：
    // C_obs,i = P_obs,i − R_z(θ)q_i。
    const Eigen::Vector3d q_w(cos_theta * q.x() - sin_theta * q.y(),
                              sin_theta * q.x() + cos_theta * q.y(), q.z());
    c_obs.push_back(obs->p_world - q_w);
    // 诊断（初始化事件，限次）：反解链输入输出。
    static int diag_count = 0;
    if (!tracker.initialized && diag_count < 12) {
      ++diag_count;
      std::cout << "[ckf-init] slot=" << slot << " trusted=" << pg.trusted(slot)
                << " theta=" << theta << " q=(" << q.x() << ", " << q.y()
                << ", " << q.z() << ")"
                << " p=(" << obs->p_world.x() << ", " << obs->p_world.y()
                << ", " << obs->p_world.z() << ")"
                << " c_obs=(" << (obs->p_world - q_w).x() << ", "
                << (obs->p_world - q_w).y() << ", "
                << (obs->p_world - q_w).z() << ")\n";
    }
  }
  const auto median3 = [](const std::vector<Eigen::Vector3d>& v) {
    Eigen::Vector3d m;
    for (int a = 0; a < 3; ++a) {
      std::vector<double> c;
      c.reserve(v.size());
      for (const Eigen::Vector3d& p : v) c.push_back(p[a]);
      std::sort(c.begin(), c.end());
      m[a] = c[c.size() / 2];
    }
    return m;
  };
  if (!tracker.initialized) {
    tracker.initialize(median3(c_obs), t);
    return;
  }
  // 逐候选门控（预测中心马氏距离，单板噪声口径）→ 中位数融合。
  const Eigen::Matrix3d s_single =
      tracker.P.block<3, 3>(0, 0) +
      kCenterObsSigma * kCenterObsSigma * Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d s_single_inv = s_single.inverse();
  if (!s_single_inv.allFinite()) return;
  std::vector<Eigen::Vector3d> inliers;
  inliers.reserve(c_obs.size());
  for (const Eigen::Vector3d& c : c_obs) {
    const Eigen::Vector3d innovation = c - tracker.center();
    const double d2 = innovation.transpose() * s_single_inv * innovation;
    if (std::isfinite(d2) && d2 <= kCenterInnovationGate) inliers.push_back(c);
  }
  if (inliers.empty()) return;
  const Eigen::Vector3d z = median3(inliers);
  const Eigen::Matrix3d r =
      (kCenterObsSigma * kCenterObsSigma / static_cast<double>(inliers.size())) *
      Eigen::Matrix3d::Identity();
  // 融合后仍超门则整帧弃用（update 内部门控）。
  tracker.update(z, r);
}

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

// RM 分支统一输出：旋转相位/角速度/半径/不确定度来自统一车辆相位模型，
// 车心位置/速度来自独立的车辆中心 KF（平移-旋转解耦：RM 只吃中心补偿
// 后的车体系坐标，其 center() 是车体系残余圆心，不再是世界圆心）。
// position 取当前最正对枪口的板的**真实板心**——整车安装几何链（geom
// 角点均值，或默认矩形先验 + 该板高度偏移），与 hit_solver/画面预测
// 同一套几何，消除"预测中心/回退瞄准与实际板面高度不一致"；
// velocity/acceleration 为 0——命中时刻预测由第五讲 hit_solver 承担
// （板面真实运动含车心平移与旋转，见 hit_solver::plate_pose）。
std::optional<Target> vehicle_target(
    const rotation::Model& rm, const plate_geom::Model& plate_model,
    const CenterTracker& center_tracker, TimePoint timestamp, bool fresh,
    const std::vector<std::pair<const Observation*, int>>& accepted_plates) {
  if (!rm.predict_ok(timestamp)) return std::nullopt;
  Target target;
  target.has_vehicle = true;
  target.center = center_tracker.center_estimate();
  target.center_velocity = center_tracker.velocity_estimate();
  // 半径 = 设备常数（圆拟合的半径估计只作诊断；拟合半径会被短弧/
  // 补偿噪声压低，直接输出会把命中预测变成系统瞄准偏差）。
  target.radius = rotation::kDefaultRadius;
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

  // 本轮修复（相位预测→装甲板四角点的刚体变换）：有本帧观测的板，用
  // 当前观测四角点反解车体坐标 p_v = R(θ_now)ᵀ·(P_now − C)（与
  // plate_geom::update 同一公式、同一 u/t 轴定义，坐标系/旋转方向与
  // 相位模型同源，无符号风险），覆盖安装几何导出值。下游 hit_solver::
  // plate_pose / plate_geom::corners_world 的前向变换给出
  //   P_pred(lead) = C(lead) + R(θ(lead))·p_v
  //                = C(lead) + Rz(θ(lead)−θ_now)·(P_now − C)
  // 即任务公式 P_pred[k] = C + Rz(Δθ)·(P_now[k] − C)，Δθ = ω·lead +
  // ½α·lead² 为相位模型预测的相位变化量，C(lead) 沿用现有中心预测
  // （纯旋转目标 = 固定旋转中心）。四角点共用同一个刚体变换：
  // 保留原始安装倾斜、板心相对车心偏移、宽高与角点空间关系（z 不随
  // Rz 改变，相邻板高度差保留）；不再出现"只更新板心 + 固定朝向
  // 矩形"（安装几何未收敛时的默认矩形先验/首存矩形约束）。预测四角
  // 经现有 corners_world → eval_plate/投影流程，画面预测框、弹道与
  // 命中判断共用同一套角点。无本帧观测的板沿用 plate_model 导出值
  // （估计几何或默认先验）。
  const double theta_now = target.yaw;  // = rm.theta_at(timestamp)
  const Eigen::Vector3d u_now(std::cos(theta_now), std::sin(theta_now), 0.0);
  const Eigen::Vector3d t_now(-std::sin(theta_now), std::cos(theta_now), 0.0);
  const Eigen::Vector3d center_now = target.center;
  std::array<const Observation*, 8> obs_by_slot{};
  for (const auto& [obs, slot] : accepted_plates) {
    if (slot < 0 || slot >= 8) continue;
    if (obs_by_slot[slot] == nullptr ||
        obs->reprojection_error < obs_by_slot[slot]->reprojection_error) {
      obs_by_slot[slot] = obs;
    }
  }
  for (int s = 0; s < target.plate_count && s < 8; ++s) {
    const Observation* obs = obs_by_slot[s];
    if (obs == nullptr) continue;
    target.plate_geom.has[s] = true;
    for (int k = 0; k < 4; ++k) {
      const Eigen::Vector3d rel = obs->corners_world[k] - center_now;
      target.plate_geom.corners[s][k] =
          Eigen::Vector3d(rel.dot(u_now), rel.dot(t_now), rel.z());
    }
  }

  // position = 最正对板的真实板心（整车安装几何链，lead=0 即当前时刻；
  // 与 hit_solver::plate_pose 完全同源，含安装高度/偏航偏移）。
  hit_solver::Input g_in;
  g_in.center = target.center;
  g_in.center_velocity = target.center_velocity;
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

void print_rm_debug(const rotation::Model& rm, const CenterTracker& ckf,
                    const TrackingState& state) {
  static int counter = 0;
  if (++counter % 30 != 0) return;
  std::cout << std::fixed << std::setprecision(3)
            << "[lesson04-rm] valid=" << (rm.valid() ? 1 : 0)
            << " fail=" << rm.fail_reason()
            << " res_center=(" << rm.center().x() << ", " << rm.center().y()
            << ", " << rm.center().z() << ")"
            << " ckf=" << (ckf.initialized ? 1 : 0)
            << " c=(" << ckf.center().x() << ", " << ckf.center().y()
            << ", " << ckf.center().z() << ")"
            << " v=(" << ckf.velocity().x() << ", " << ckf.velocity().y()
            << ", " << ckf.velocity().z() << ")"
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
// RM：整车统一相位模型（rotation::Model），负责旋转目标；车心平移由
// 独立的车辆中心 6 维恒速度 KF 估计（平移-旋转解耦：RM 只吃中心补偿
// 后的车体系坐标，输出的 center/center_velocity 来自该 KF）；两个模型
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
    // 换靶/重锚：中心 KF 软重置（速度清零不带入新目标；位置保持连续，
    // 不跳补偿坐标系、不打爆接管证据——全量重置会引发连环重锚与 λ 崩溃）。
    g_center_tracker.soft_reset();
  }
  // ---- 整车平移-旋转解耦：中心 KF 推进（预测到本帧）并给出补偿中心 ----
  // 旋转模型只吃中心补偿后的车体系坐标（观测 − 车辆中心估计），整车
  // 平移不进入旋转状态；plate_geom 反变换同样以 KF 中心为参考。
  const Eigen::Vector3d comp_center =
      g_center_tracker.advance(timestamp, observations, state.rotation);
  // 同帧观测先全部入窗，refit_frame() 统一关联+拟合一次：逐板重复拟合
  // 会把同帧多板当成独立时间样本、多次推动圆心，且权重/接受判定逐板
  // 漂移。
  for (const Observation& o : observations) {
    const Eigen::Vector3d rel = o.p_world - comp_center;
    state.rotation.add(rel.x(), rel.y(), rel.z(), o.world_yaw, timestamp);
  }
  const std::vector<int> slots = state.rotation.refit_frame();
  std::vector<std::pair<const Observation*, int>> accepted_plates;
  accepted_plates.reserve(observations.size());
  for (std::size_t i = 0; i < observations.size() && i < slots.size(); ++i) {
    const int slot = slots[i];
    if (slot < 0) continue;
    // 槽位关联被接受的观测 → 反变换到车体坐标系，校正该物理板的安装
    // 几何（检测只校正模型参数；拒帧/丢检/换板都不重置）。几何只在
    // 中心 KF 已收敛时存储：自举期补偿中心 ≈ 单板位置，此时存储会把
    // 几何锚在错误原点（q≈0），反解退化为"中心=板位置"并锁定漂移。
    if (g_center_tracker.initialized) {
      state.plate_geom.update(slot, observations[i].corners_world.data(),
                              comp_center, state.rotation.theta_at(timestamp),
                              kPlateCount);
    }
    accepted_plates.push_back({&observations[i], slot});
  }
  // 用本帧被接受板反解车辆中心（C_obs,i = P_obs,i − R_z(θ)q_i），鲁棒
  // 融合后单帧更新一次中心 KF（禁止同帧重复更新；异常观测剔除，融合
  // 后仍超门整帧弃用）。
  if (state.rotation.valid()) {
    center_update_from_plates(g_center_tracker, accepted_plates,
                              state.rotation.theta_at(timestamp),
                              state.rotation, state.plate_geom, timestamp);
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
    static int rm_diag_counter = 0;
    if (++rm_diag_counter % 60 == 0) {  // 诊断（限次）：模型健康度
      std::cout << "[rm-diag] valid=" << state.rotation.valid()
                << " fail=" << state.rotation.fail_reason()
                << " omega=" << state.rotation.omega()
                << " n_obs=" << observations.size()
                << " gen=" << state.rotation.generation()
                << " reanchors=" << state.rotation.reanchor_count() << "\n";
    }
  }
  state.model_selector.update(state.rotation.omega(),
                              state.rotation.predict_ok(timestamp));

  // ---- RM 退出与目标切换的状态残留清理（旋转→静止/平移切换修复）----
  // 残留来源（修复前行为）：
  //   ① 换靶后 RM 仍按旧相位/ω/α 外推输出：模型内部持续失配重锚要等
  //      kReanchorMismatchS=1.2 s，期间 valid_ 锁存为真、predict_ok 走
  //      COASTING 上限（3 s）、ω 仍是旧值 → 选择器继续选 RM；
  //   ② CA 卡尔曼在 RM 期间每帧无条件 kalman_update 吃旋转板观测，状态
  //      被旋转污染；切回 CA 后旧预测位置距新目标数米，关联门拒收 →
  //      hold 沿旧旋转速度外推 + kLostTimeout 后重置才重新初始化；
  //   ③ 切回 CA 后 RM 相位/ω/α/窗口/板几何/车辆中心 KF 原样保留，重入
  //      RM 可被陈旧状态驱动。
  // 修复：
  //   ① 快速退出：RM 模式且本帧有观测、但距最近被接受样本已超过
  //      kRmExitRejectS（有数据却持续失配 = 换靶）→ 强制选择器回 CA，
  //      状态清理由下方边沿处理统一完成。无观测帧不触发（E023 COASTING
  //      恢复口径不变）。
  //   ② RM→CA 边沿（快速退出或自然退出）：清除仅属于 RM 的预测状态
  //      （相位/ω/α/窗口样本/板几何代际/车辆中心 KF），CA 卡尔曼一并
  //      重置、用当前有效观测两帧重建——旧 RM 轨迹位置不得作 CA 初始
  //      状态；预测框/目标位置/瞄准指令自本帧起统一走 CA。重入 RM 需
  //      旋转模型从新数据重新收敛并连续 kEntryConfirmFrames 帧满足
  //      进入条件（旧状态不可能再触发重入）。
  if (state.model_selector.mode() == training::model_selector::Mode::RM &&
      !observations.empty() &&
      state.rotation.data_age_s(timestamp) > kRmExitRejectS) {
    state.model_selector.reset();  // 强制回 CA；状态清理由下方边沿处理完成
    std::cout << "[rm-switch] mismatch exit: observations present but no "
                 "accept > " << kRmExitRejectS << "s\n";
  }
  const bool rm_mode =
      state.model_selector.mode() == training::model_selector::Mode::RM;
  if (!rm_mode && state.was_rm_mode) {
    state.rotation.reset();     // 相位/ω/α/窗口全部失效（generation++ → 下一帧板几何随之作废）
    g_center_tracker.reset();   // 车辆中心预测作废（RM 专属状态，CA 不读）
    state.reset();              // CA KF/预测可视化/rm_aim 回写字段清零（不动 rotation/selector）
    std::cout << "[rm-switch] RM -> CA: rotation/center/CA state cleared, "
                 "CA rebuilds from current observations\n";
  }
  state.was_rm_mode = rm_mode;
  // RM 分支统一输出：旋转相位/角速度来自统一车辆相位模型，车心位置/
  // 速度来自独立车辆中心 KF；position 为当前最正对枪口的板，保证
  // CA↔RM 切换时目标身份连续。
  const auto rm_target = [&](bool fresh) -> std::optional<Target> {
    return vehicle_target(state.rotation, state.plate_geom, g_center_tracker,
                          timestamp, fresh, accepted_plates);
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
      if (kDebugPrint) print_rm_debug(state.rotation, g_center_tracker, state);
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
