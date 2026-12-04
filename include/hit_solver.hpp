#pragma once
// 弹丸飞行时间与旋转目标运动的耦合解算，及命中时刻逐板可命中性选择。
//
// 不动点方程：t* = d(P_target(latency + t*)) / (v₀·cosφ)，φ 为抛物线仰角
// （真空弹道）。相位预测 θ_hit = θ_now + ω·Δt + ½α·Δt²；逐板评估命中
// 时刻位置/法线/射线-板面交点/板内区域/入射角，在可命中板（入射角
// ≤ kMaxImpactAngle）中选最正对者；PlateLock 保证相邻帧板身份连续
// （锁定板可命中时保持，切换需不可命中或候选连续多帧明显更优）。
//
// 时间口径：latency = 图像年龄 + 管道延迟；预测时刻 = 图像时刻 +
// latency + t_flight，不再重复补偿延迟。坐标：muzzle/center 均为云台
// 原点系，aim_point = 板位置 − muzzle（枪口偏移只处理一次）。
// 收敛：|g′| ≈ (r·ω + |vc|)/v₀ ≪ 1，3~5 次迭代残差 <0.1 ms。
//
#include "armor_plate.hpp"
#include "plate_geometry.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace hit_solver {

constexpr int kMaxIterations = 5;
constexpr double kGravity = 9.81;  // m/s²，真空抛物线
// 板面与入射射线的 3D 夹角超过它判为不可命中；N=4 时恒有板 ≤45°。
constexpr double kMaxImpactAngle = 1.047;  // rad = 60°
// 板身份锁定迟滞：锁定板可命中时保持；切换需锁定板确实不可命中（立即）
// 或候选板连续 kSwitchConfirmFrames 帧优 kSwitchHysteresis 以上（防止
// 边界带相邻帧横跳，命中点 0.3 m 跳变）。槽位 i 对应板 θ+i·2π/N，身份稳定。
constexpr double kSwitchHysteresis = 0.10;  // rad
constexpr int kSwitchConfirmFrames = 3;

// 命中板身份锁定状态（跨帧持久，调用方持有）。
struct PlateLock {
  int slot = -1;            // 当前锁定槽位；-1 = 未锁定
  int candidate = -1;       // 待确认的更优槽位
  int confirm_count = 0;    // 候选连续更优帧数
  int switch_count = 0;     // 诊断：切换总次数
  int eval_count = 0;       // 诊断：评估总次数

  void reset() {
    slot = -1;
    candidate = -1;
    confirm_count = 0;
    switch_count = 0;
    eval_count = 0;
  }
};

struct Input {
  Eigen::Vector3d muzzle = Eigen::Vector3d::Zero();          // 枪口位置（云台原点系，m）
  Eigen::Vector3d center = Eigen::Vector3d::Zero();          // 旋转中心（同系）
  Eigen::Vector3d center_velocity = Eigen::Vector3d::Zero(); // 车心速度（m/s）
  double radius = 0.21;                                      // m
  double theta_now = 0.0;                                    // rad，统一车辆相位
  double omega = 0.0;                                        // rad/s
  double alpha = 0.0;                                        // rad/s²，相位角加速度
  int plate_count = 4;
  double bullet_speed = 0.0;                                 // m/s
  double latency = 0.0;                                      // s = 图像年龄 + 管道延迟估计
  // ---- 模型不确定度（RotationModel 输出，供 aim_sigma）----
  double sigma_center = 0.0;                                 // m，σ_C（单轴）
  double sigma_radius = 0.0;                                 // m
  double sigma_theta = 0.0;                                  // rad，σ_θ（参考时刻）
  double sigma_omega = 0.0;                                  // rad/s
  // 板面有效区域（默认矩形先验 = 统一矩形模型 armor_plate，E028 任务二：
  // 真实装甲板为矩形，各路径共用同一套物理尺寸；仅 geom.has[slot]=false
  // 时使用）。
  double plate_half_width = armor_plate::kWidth * 0.5;   // 0.070 m
  double plate_half_height = armor_plate::kHeight * 0.5;  // 0.030 m
  // 每块物理板的高度偏移（m，相对圆拟合中心 z；板位置/弹道交点/命中
  // 区域检查共用同一套三维几何）。默认全 0 = 各板共用中心高度。
  double plate_z_offset[8] = {};
  // 每块物理板的安装几何（车体坐标系 4 角点，随板身份；由 plate_geom::
  // Model 多帧估计，预测框/命中检查共用）。has=false → 默认矩形先验。
  PlateGeometrySet geom;
};

struct Result {
  bool ok = false;
  bool feasible = false;         // 命中时刻存在姿态/位置可行的板
  int slot = 0;                  // 选中板的槽位（与 RotationModel 同一相位定义）
  double t_flight = 0.0;         // s
  double lead_time = 0.0;        // s，预测总时长（latency + t_flight）
  Eigen::Vector3d aim_point = Eigen::Vector3d::Zero();  // 枪口→命中点（m）
  double pitch_angle = 0.0;      // rad，含重力补偿仰角
  double horizon_distance = 0.0; // m，水平距离
  // 命中时刻选中板的外法线与入射射线的 3D 夹角（rad）。
  double impact_angle_rad = 0.0;
  // 命中点位置预测不确定度（1σ，m）：
  // σ² = 2σ_C² + σ_R² + R²·(σ_θ² + (σ_ω·lead)²)。
  double aim_sigma = 0.0;
  int iterations = 0;
};

// ---- 旋转靶板面几何（画面预测四边形与命中检查共用同一套定义）----
// 板面由 4 角点给出（顺序：左上/右上/右下/左下，面向板正面看）；板正面
// 法线 n_front = (c1−c0)×(c3−c0) 归一化（角点序保证指向枪一侧；若用外法
// 线 u(φ)，正对枪口的板 d·u ≈ −1（入射角 ≈180°），会把背面板判成"可命
// 中"——2026-12-02 定位的符号错误，实机甩飞的主因之一）。
// 几何来源（优先级）：geom.has[slot] 的整车模型安装几何（车体坐标系
// 角点，经 T_world_vehicle(t) 外推，支持上窄下宽/前后偏移/安装倾角/
// 独立高度）；否则默认矩形先验（plate_half_width/height + 槽位高度偏移，
// 估计收敛前的种子，与 plate_geom::Model 的初始先验一致）。
struct PlatePose {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();      // 板中心（角点均值）
  Eigen::Vector3d front_normal = Eigen::Vector3d::Zero();  // 板正面法线（指向枪一侧）
  Eigen::Vector3d tangent = Eigen::Vector3d::Zero();       // 顶边方向
  Eigen::Vector3d corners[4]{};                            // 左上/右上/右下/左下
};

inline PlatePose plate_pose(const Input& in, double lead, int slot) {
  PlatePose g;
  const Eigen::Vector3d center_lead = in.center + in.center_velocity * lead;
  if (slot >= 0 && slot < 8 && in.geom.has[slot]) {
    // 整车模型安装几何：p_world = T_world_vehicle(lead) × P_vehicle，
    // 与画面预测四边形同一套角点、同一预测姿态。
    plate_geom::corners_world(center_lead, in.theta_now, in.omega, in.alpha,
                              lead, in.geom.corners[slot], g.corners);
    const Eigen::Vector3d n =
        (g.corners[1] - g.corners[0]).cross(g.corners[3] - g.corners[0]);
    const double area = n.norm();
    if (!(area > 1e-9)) {
      // 退化几何：回退默认矩形先验。
      g = PlatePose{};
    } else {
      g.front_normal = n / area;
      g.tangent = (g.corners[1] - g.corners[0]).normalized();
      g.position = 0.25 * (g.corners[0] + g.corners[1] + g.corners[2] +
                           g.corners[3]);
      return g;
    }
  }
  // 默认矩形先验（估计收敛前的种子）。
  const double phi =
      in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead +
      slot * 2.0 * kPi / in.plate_count;
  const double z =
      in.center.z() +
      ((slot >= 0 && slot < 8) ? in.plate_z_offset[slot] : 0.0);
  g.position =
      center_lead +
      in.radius * Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0) +
      Eigen::Vector3d(0.0, 0.0, z - in.center.z());
  g.front_normal = Eigen::Vector3d(-std::cos(phi), -std::sin(phi), 0.0);
  g.tangent = Eigen::Vector3d(-std::sin(phi), std::cos(phi), 0.0);
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  g.corners[0] = g.position - in.plate_half_width * g.tangent +
                 in.plate_half_height * up;  // 左上
  g.corners[1] = g.position + in.plate_half_width * g.tangent +
                 in.plate_half_height * up;  // 右上
  g.corners[2] = g.position + in.plate_half_width * g.tangent -
                 in.plate_half_height * up;  // 右下
  g.corners[3] = g.position - in.plate_half_width * g.tangent -
                 in.plate_half_height * up;  // 左下
  return g;
}

namespace {
// 板 i 在 lead 时刻的位置（板中心 = 角点均值；统一相位 + 车心平移 +
// 该物理板的安装几何/高度偏移）。
inline Eigen::Vector3d plate_position(const Input& in, double lead, int slot) {
  return plate_pose(in, lead, slot).position;
}
}  // namespace

// 板中心在 lead 时刻的世界速度（与 plate_pose 同一几何链）：整车安装
// 几何用角点均值的解析导数（车体系角点，安装偏航/倾角/高度差/半径偏移
// 都体现在内）；默认矩形先验退化为 r·ω_eff·t̂(φ)。供视线角速度等派生
// 量使用——真实板面运动，不是整圆近似。
inline Eigen::Vector3d plate_velocity(const Input& in, double lead, int slot) {
  const double th = in.theta_now + in.omega * lead +
                   0.5 * in.alpha * lead * lead;
  const double w = in.omega + in.alpha * lead;
  if (slot >= 0 && slot < 8 && in.geom.has[slot]) {
    return plate_geom::plate_center_velocity(in.center_velocity, in.theta_now,
                                             in.omega, in.alpha, lead,
                                             in.geom.corners[slot]);
  }
  const double phi = th + slot * 2.0 * kPi / in.plate_count;
  return in.center_velocity +
         in.radius * w *
             Eigen::Vector3d(-std::sin(phi), std::cos(phi), 0.0);
}

namespace {

// 线段 muzzle→target 是否先穿过另一块装甲板。只检查命中点之前的
// 交点，避免把目标板自身或目标板后方的板误判为遮挡。
inline bool segment_hits_plate_before_target(
    const Eigen::Vector3d& muzzle, const Eigen::Vector3d& target,
    const PlatePose& blocker) {
  const Eigen::Vector3d ray = target - muzzle;
  const double denom = ray.dot(blocker.front_normal);
  if (std::abs(denom) < 1e-9) return false;
  const double t =
      (blocker.position - muzzle).dot(blocker.front_normal) / denom;
  if (!(t > 1e-4 && t < 1.0 - 1e-3)) return false;
  const Eigen::Vector3d hit = muzzle + t * ray;
  for (int k = 0; k < 4; ++k) {
    const Eigen::Vector3d edge =
        blocker.corners[(k + 1) % 4] - blocker.corners[k];
    if (edge.cross(hit - blocker.corners[k])
            .dot(blocker.front_normal) < -1e-8) {
      return false;
    }
  }
  return true;
}

inline bool occluded_by_other_plate(const Input& in, double lead, int slot,
                                    const Eigen::Vector3d& muzzle,
                                    const Eigen::Vector3d& target) {
  const int count = std::min(in.plate_count, 8);
  for (int other = 0; other < count; ++other) {
    if (other == slot) continue;
    const PlatePose blocker = plate_pose(in, lead, other);
    if (segment_hits_plate_before_target(muzzle, target, blocker)) return true;
  }
  return false;
}

// 单板可命中性评估：正反面、射线与目标板交点、板内区域，以及其他
// 装甲板对枪口视线的实际遮挡。
inline void eval_plate(const Input& in, double lead, int slot,
                       const Eigen::Vector3d& muzzle, double* out_impact,
                       bool* out_intersection_ok) {
  // 与画面预测四边形共用同一套板面几何：命中检查的板姿态/角点/法线
  // 都来自 plate_pose（整车模型安装几何或默认矩形先验），不是世界轴
  // 对齐外接矩形，也不是固定 140×60 矩形。
  const PlatePose g = plate_pose(in, lead, slot);
  const Eigen::Vector3d ray = g.position - muzzle;
  const double ray_len = ray.norm();
  if (!(ray_len > 1e-6)) {
    if (out_impact) *out_impact = 1e9;
    if (out_intersection_ok) *out_intersection_ok = false;
    return;
  }
  const Eigen::Vector3d d = ray / ray_len;
  const double impact =
      std::acos(std::clamp(d.dot(g.front_normal), -1.0, 1.0));
  const double dn = d.dot(g.front_normal);
  const bool inter_ok = dn > 1e-6 && ray.dot(g.front_normal) > 0.0;
  bool inside = false;
  if (inter_ok) {
    // 射线-板面交点落在 4 角点张成的板面凸四边形内（叉积符号一致法，
    // 对非矩形/梯形/倾斜板同样精确）。
    const Eigen::Vector3d hit = muzzle + (ray.dot(g.front_normal) / dn) * d;
    inside = true;
    for (int k = 0; k < 4; ++k) {
      const Eigen::Vector3d edge = g.corners[(k + 1) % 4] - g.corners[k];
      if (edge.cross(hit - g.corners[k]).dot(g.front_normal) < -1e-9) {
        inside = false;
        break;
      }
    }
  }
  // 可见性门（正反面/车体遮挡由三维几何判定）：板背面或被车体遮挡时
  // 弹丸物理上打不到该板（入射角门只挡背面板；此处把"车身另一侧"也
  // 纳入命中判定，与画面可见性同一几何口径）。
  const Eigen::Vector3d center_lead = in.center + in.center_velocity * lead;
  const bool front_facing =
      plate_geom::visibility_of(g.corners, muzzle, center_lead) ==
      plate_geom::Visibility::VISIBLE;
  const bool line_of_sight_clear =
      front_facing &&
      !occluded_by_other_plate(in, lead, slot, muzzle, g.position);
  if (out_impact) *out_impact = impact;
  if (out_intersection_ok) {
    *out_intersection_ok = inter_ok && inside && line_of_sight_clear;
  }
}

// 逐板可命中性评估 + 命中板身份锁定：命中时刻位置、法线、射线-板面
// 交点、板内区域、入射角；锁定状态下优先保持当前板。
inline int select_plate(const Input& in, double lead, const Eigen::Vector3d& muzzle,
                        double* out_impact, bool* out_intersection_ok,
                        PlateLock* lock = nullptr) {
  // 逐板评估（板 i 的物理身份固定：θ+i·2π/N；几何口径与 eval_plate 完全
  // 一致——同一预测姿态的射线-板面交点 + 角点四边形命中区域 + 入射角）。
  struct Eval {
    double impact;
    bool inter_ok;
  };
  Eval evals[8];
  const int np = std::min(in.plate_count, 8);
  int best_slot = -1;
  double best_impact = 1e9;
  bool best_feasible = false;
  for (int i = 0; i < np; ++i) {
    double impact = 0.0;
    bool inter_ok = false;
    eval_plate(in, lead, i, muzzle, &impact, &inter_ok);
    evals[i] = {impact, inter_ok};
    if (evals[i].inter_ok && impact <= kMaxImpactAngle &&
        impact < best_impact) {
      best_slot = i;
      best_impact = impact;
      best_feasible = true;
    }
  }

  // 没有任何可见、无遮挡且几何可命中的板时，不允许退化到槽位 0。
  // 保留已有锁定状态，等待下一帧重新出现有效候选。
  if (!best_feasible) return -1;

  // ---- 命中板身份锁定 ----
  int chosen = best_slot;
  if (lock) {
    ++lock->eval_count;
    if (lock->slot >= 0 && lock->slot < np) {
      const Eval& locked = evals[lock->slot];
      const bool locked_feasible =
          locked.inter_ok && locked.impact <= kMaxImpactAngle;
      if (locked_feasible) {
        if (best_slot == lock->slot) {
          // 锁定板仍是最优：候选作废。
          lock->candidate = -1;
          lock->confirm_count = 0;
        } else if (best_feasible &&
                   best_impact <= locked.impact - kSwitchHysteresis) {
          // 候选板明显更优：连续确认后才切换。
          if (lock->candidate == best_slot) {
            ++lock->confirm_count;
          } else {
            lock->candidate = best_slot;
            lock->confirm_count = 1;
          }
          if (lock->confirm_count >= kSwitchConfirmFrames) {
            lock->slot = best_slot;
            ++lock->switch_count;
            lock->candidate = -1;
            lock->confirm_count = 0;
            chosen = best_slot;
          } else {
            chosen = lock->slot;  // 未确认前保持锁定
          }
        } else {
          lock->candidate = -1;
          lock->confirm_count = 0;
          chosen = lock->slot;
        }
      } else {
        // 锁定板确实不可命中：立即切换。
        lock->slot = best_slot;
        ++lock->switch_count;
        lock->candidate = -1;
        lock->confirm_count = 0;
        chosen = best_slot;
      }
    } else {
      // 未锁定：锁定当前最优板。
      lock->slot = best_slot;
      lock->candidate = -1;
      lock->confirm_count = 0;
      chosen = best_slot;
    }
  }

  if (out_impact) *out_impact = evals[chosen].impact;
  if (out_intersection_ok) *out_intersection_ok = evals[chosen].inter_ok;
  return chosen;
}

inline bool fill_result(const Input& in, double t_flight, Result& out,
                        PlateLock* lock) {
  const double lead = in.latency + t_flight;
  double impact = 0.0;
  bool inter_ok = false;
  const int slot = select_plate(in, lead, in.muzzle, &impact, &inter_ok, lock);
  if (slot < 0) return false;
  const Eigen::Vector3d plate_pos = plate_position(in, lead, slot);
  const Eigen::Vector3d aim = plate_pos - in.muzzle;
  const double d = std::hypot(aim.x(), aim.y());
  const double phi = std::atan2(aim.z() + 0.5 * kGravity * t_flight * t_flight, d);
  out.t_flight = t_flight;
  out.lead_time = lead;
  out.aim_point = aim;
  out.pitch_angle = phi;
  out.horizon_distance = d;
  out.impact_angle_rad = impact;
  out.slot = slot;
  out.feasible = inter_ok && impact <= kMaxImpactAngle;
  // 不确定度传播：σ² = 2σ_C² + σ_R² + R²·(σ_θ² + (σ_ω·lead)²)。
  const double sigma_theta_hit2 =
      in.sigma_theta * in.sigma_theta +
      std::pow(in.sigma_omega * lead, 2);
  const double var = 2.0 * in.sigma_center * in.sigma_center +
                     in.sigma_radius * in.sigma_radius +
                     in.radius * in.radius * sigma_theta_hit2;
  out.aim_sigma = std::sqrt(var);
  return true;
}

// 固定槽位解算：不经过选板/板锁，直接解 slot 的命中点与可命中性。
// fire_offset：相对当前帧的额外开火延迟（s，含等待/云台转动剩余时间），
// 命中时刻 lead = latency + fire_offset + t_flight（延迟与飞行时间只叠加
// 一次）。预测换板期间以 fire_offset = 剩余转动时间瞄准 B 的未来命中点。
inline Result solve_slot(const Input& in, int slot, double fire_offset = 0.0) {
  Result out;
  if (!(in.bullet_speed > 0.0) || !in.muzzle.allFinite() ||
      !in.center.allFinite() || !in.center_velocity.allFinite() ||
      !(in.radius > 0.0) || !std::isfinite(in.theta_now) ||
      !std::isfinite(in.omega) || !std::isfinite(in.alpha) ||
      !std::isfinite(in.latency) || !std::isfinite(fire_offset) ||
      in.plate_count <= 0 ||
      slot < 0 || slot >= in.plate_count) {
    return out;
  }

  // 初值：直线距离 / 弹速。
  double t = (in.center - in.muzzle).norm() / in.bullet_speed;
  if (!(t > 0.0)) return out;

  for (int i = 0; i < kMaxIterations; ++i) {
    out.iterations = i + 1;
    const double lead = in.latency + fire_offset + t;
    const Eigen::Vector3d plate_pos = plate_position(in, lead, slot);
    const Eigen::Vector3d aim = plate_pos - in.muzzle;
    const double d = std::hypot(aim.x(), aim.y());
    const double phi = std::atan2(aim.z() + 0.5 * kGravity * t * t, d);
    const double cos_phi = std::cos(phi);
    if (!(std::abs(cos_phi) > 1e-6)) return out;
    const double t_new = d / (in.bullet_speed * cos_phi);
    if (!std::isfinite(t_new) || t_new <= 0.0) return out;
    if (std::abs(t_new - t) < 1e-6) {
      t = t_new;
      break;
    }
    t = t_new;
  }

  const double lead = in.latency + fire_offset + t;
  double impact = 0.0;
  bool inter_ok = false;
  eval_plate(in, lead, slot, in.muzzle, &impact, &inter_ok);
  const Eigen::Vector3d plate_pos = plate_position(in, lead, slot);
  const Eigen::Vector3d aim = plate_pos - in.muzzle;
  const double d = std::hypot(aim.x(), aim.y());
  const double phi = std::atan2(aim.z() + 0.5 * kGravity * t * t, d);
  out.t_flight = t;
  out.lead_time = lead;
  out.aim_point = aim;
  out.pitch_angle = phi;
  out.horizon_distance = d;
  out.impact_angle_rad = impact;
  out.slot = slot;
  out.feasible = inter_ok && impact <= kMaxImpactAngle;
  // 不确定度传播（与 fill_result 同口径）：σ² = 2σ_C² + σ_R² +
  // R²·(σ_θ² + (σ_ω·lead)²)。
  const double sigma_theta_hit2 =
      in.sigma_theta * in.sigma_theta +
      std::pow(in.sigma_omega * lead, 2);
  const double var = 2.0 * in.sigma_center * in.sigma_center +
                     in.sigma_radius * in.sigma_radius +
                     in.radius * in.radius * sigma_theta_hit2;
  out.aim_sigma = std::sqrt(var);
  out.ok = true;
  return out;
}
}  // namespace

// lock 为调用方持有的板身份锁定状态；nullptr 时逐帧独立选择。
inline Result solve(const Input& in, PlateLock* lock = nullptr) {
  Result out;
  if (!(in.bullet_speed > 0.0) || !in.muzzle.allFinite() ||
      !in.center.allFinite() || !in.center_velocity.allFinite() ||
      !(in.radius > 0.0) || !std::isfinite(in.theta_now) ||
      !std::isfinite(in.omega) || !std::isfinite(in.alpha) ||
      !std::isfinite(in.latency) || in.plate_count <= 0) {
    return out;
  }

  // 初值：直线距离 / 弹速。
  double t = (in.center - in.muzzle).norm() / in.bullet_speed;
  if (!(t > 0.0)) return out;

  for (int i = 0; i < kMaxIterations; ++i) {
    out.iterations = i + 1;
    const double lead = in.latency + t;
    const Eigen::Vector3d center_lead = in.center + in.center_velocity * lead;
    const double phi_shoot =
        std::atan2(in.muzzle.y() - center_lead.y(),
                   in.muzzle.x() - center_lead.x());
    const double theta_fire =
        in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead;
    // 迭代槽位：锁定板优先（与最终选择一致）；未锁定时取最正对枪口的板。
    int slot;
    if (lock && lock->slot >= 0 && lock->slot < in.plate_count) {
      slot = lock->slot;
    } else {
      slot = static_cast<int>(std::lround(
          std::remainder(phi_shoot - theta_fire, 2.0 * kPi) * in.plate_count /
          (2.0 * kPi)));
    }
    // 迭代位置与最终 fill_result 同一套几何（含该物理板高度偏移）。
    const Eigen::Vector3d plate_pos = plate_position(in, lead, slot);
    const Eigen::Vector3d aim = plate_pos - in.muzzle;
    const double d = std::hypot(aim.x(), aim.y());
    const double phi = std::atan2(aim.z() + 0.5 * kGravity * t * t, d);
    const double cos_phi = std::cos(phi);
    if (!(std::abs(cos_phi) > 1e-6)) return out;
    const double t_new = d / (in.bullet_speed * cos_phi);
    if (!std::isfinite(t_new) || t_new <= 0.0) return out;
    if (std::abs(t_new - t) < 1e-6) {
      t = t_new;
      out.ok = fill_result(in, t, out, lock);
      return out;
    }
    t = t_new;
  }
  // 迭代上限：线性收敛（|g′|≈0.05），5 次后残差 <1 ms，直接输出。
  out.ok = fill_result(in, t, out, lock);
  return out;
}

}  // namespace hit_solver
}  // namespace training
