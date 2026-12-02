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
  // 板面有效区域（标准小装甲 140×60 mm 的一半）。
  double plate_half_width = 0.070;
  double plate_half_height = 0.030;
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

namespace {
// 板 i 在命中时刻的位置（统一相位 + 车心平移）。
inline Eigen::Vector3d plate_position(const Input& in, double lead, int slot) {
  const double phi = in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead +
                     slot * 2.0 * kPi / in.plate_count;
  return in.center + in.center_velocity * lead +
         in.radius * Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0);
}

// 逐板可命中性评估 + 命中板身份锁定：命中时刻位置、法线、射线-板面
// 交点、板内区域、入射角；锁定状态下优先保持当前板。
inline int select_plate(const Input& in, double lead, const Eigen::Vector3d& muzzle,
                        double* out_impact, bool* out_intersection_ok,
                        PlateLock* lock = nullptr) {
  const double theta_hit =
      in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead;
  // 逐板评估（板 i 的物理身份固定：θ+i·2π/N）。
  struct Eval {
    double impact;
    bool inter_ok;
  };
  Eval evals[8];
  const int np = std::min(in.plate_count, 8);
  int best_slot = 0;
  double best_impact = 1e9;
  bool best_feasible = false;
  for (int i = 0; i < np; ++i) {
    const double phi = theta_hit + i * 2.0 * kPi / in.plate_count;
    const Eigen::Vector3d plate = plate_position(in, lead, i);
    const Eigen::Vector3d ray = plate - muzzle;
    const double ray_len = ray.norm();
    // 板正面的朝向（指向枪一侧）＝ −u(φ)：u(φ) 是从车心指向板的外法线，
    // 子弹命中正面要求 d·n_front > 0（d 为枪口→板的射线方向）。若用
    // 外法线 u(φ)，正对枪口的板 d·u ≈ −1（入射角 ≈180°），会把背面板
    // 判成"可命中"、正对板判成"不可命中"（2026-12-02 定位的符号错误，
    // 实机甩飞的主因之一）。
    const Eigen::Vector3d normal(-std::cos(phi), -std::sin(phi), 0.0);
    if (!(ray_len > 1e-6)) {
      evals[i] = {1e9, false};
      continue;
    }
    const Eigen::Vector3d d = ray / ray_len;  // 枪口→板中心的射线方向
    // 板外法线与入射射线的 3D 夹角。
    const double impact =
        std::acos(std::clamp(d.dot(normal), -1.0, 1.0));
    // 射线-板面交点（板局部坐标检查；中心瞄准时交点即板中心）。
    const double dn = d.dot(normal);
    const bool inter_ok = dn > 1e-6 && ray.dot(normal) > 0.0;
    bool inside = false;
    if (inter_ok) {
      const Eigen::Vector3d hit = muzzle + (ray.dot(normal) / dn) * d;
      const Eigen::Vector3d off = hit - plate;
      const Eigen::Vector3d tangent(-std::sin(phi), std::cos(phi), 0.0);
      inside = std::abs(off.dot(tangent)) <= in.plate_half_width + 1e-9 &&
               std::abs(off.z()) <= in.plate_half_height + 1e-9;
    }
    evals[i] = {impact, inter_ok && inside};
    if (evals[i].inter_ok && impact <= kMaxImpactAngle &&
        impact < best_impact) {
      best_slot = i;
      best_impact = impact;
      best_feasible = true;
    }
  }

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

inline void fill_result(const Input& in, double t_flight, Result& out,
                        PlateLock* lock) {
  const double lead = in.latency + t_flight;
  double impact = 0.0;
  bool inter_ok = false;
  const int slot = select_plate(in, lead, in.muzzle, &impact, &inter_ok, lock);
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
}

// 单板可命中性评估（与 select_plate 同一几何口径：入射角 + 射线-板面
// 交点 + 板内区域），无板锁。
inline void eval_plate(const Input& in, double lead, int slot,
                       const Eigen::Vector3d& muzzle, double* out_impact,
                       bool* out_intersection_ok) {
  const double theta_hit =
      in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead;
  const double phi = theta_hit + slot * 2.0 * kPi / in.plate_count;
  const Eigen::Vector3d plate = plate_position(in, lead, slot);
  const Eigen::Vector3d ray = plate - muzzle;
  const double ray_len = ray.norm();
  // 板正面朝向（指向枪一侧）＝ −u(φ)：与 select_plate 同口径，见其注释。
  const Eigen::Vector3d normal(-std::cos(phi), -std::sin(phi), 0.0);
  if (!(ray_len > 1e-6)) {
    if (out_impact) *out_impact = 1e9;
    if (out_intersection_ok) *out_intersection_ok = false;
    return;
  }
  const Eigen::Vector3d d = ray / ray_len;
  const double impact = std::acos(std::clamp(d.dot(normal), -1.0, 1.0));
  const double dn = d.dot(normal);
  const bool inter_ok = dn > 1e-6 && ray.dot(normal) > 0.0;
  bool inside = false;
  if (inter_ok) {
    const Eigen::Vector3d hit = muzzle + (ray.dot(normal) / dn) * d;
    const Eigen::Vector3d off = hit - plate;
    const Eigen::Vector3d tangent(-std::sin(phi), std::cos(phi), 0.0);
    inside = std::abs(off.dot(tangent)) <= in.plate_half_width + 1e-9 &&
             std::abs(off.z()) <= in.plate_half_height + 1e-9;
  }
  if (out_impact) *out_impact = impact;
  if (out_intersection_ok) *out_intersection_ok = inter_ok && inside;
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
    const double phi_plate = theta_fire + slot * 2.0 * kPi / in.plate_count;
    const Eigen::Vector3d plate_dir(std::cos(phi_plate), std::sin(phi_plate),
                                    0.0);
    const Eigen::Vector3d plate_pos =
        in.center + in.center_velocity * lead + in.radius * plate_dir;
    const Eigen::Vector3d aim = plate_pos - in.muzzle;
    const double d = std::hypot(aim.x(), aim.y());
    const double phi = std::atan2(aim.z() + 0.5 * kGravity * t * t, d);
    const double cos_phi = std::cos(phi);
    if (!(std::abs(cos_phi) > 1e-6)) return out;
    const double t_new = d / (in.bullet_speed * cos_phi);
    if (!std::isfinite(t_new) || t_new <= 0.0) return out;
    if (std::abs(t_new - t) < 1e-6) {
      t = t_new;
      fill_result(in, t, out, lock);
      out.ok = true;
      return out;
    }
    t = t_new;
  }
  // 迭代上限：线性收敛（|g′|≈0.05），5 次后残差 <1 ms，直接输出。
  fill_result(in, t, out, lock);
  out.ok = true;
  return out;
}

}  // namespace hit_solver
}  // namespace training
