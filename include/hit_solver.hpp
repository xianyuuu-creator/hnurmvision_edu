#pragma once
// 第三轮算法修改建立、第十轮重构：弹丸飞行时间与旋转目标运动的耦合解算，
// 以及命中时刻的逐板可命中性选择。
//
// 耦合方程（不动点）：
//   t* = g(t*) = d(P_target(latency + t*)) / (v₀ · cos φ)
// 其中 P_target(τ) 是旋转运动学在"τ 时刻最正对枪口的那块板"上的位置
// （含车心平移），φ 由抛物线仰角解给出（仿真器为真空抛物线，无阻力）。
//
// 第十轮（统一车辆相位）：
//   相位预测 θ_hit = θ_now + ω·Δt + ½α·Δt²（α 为统一相位角加速度，
//   RotationModel 岭回归输出，数据不足时为 0，公式自动退化为线性）。
//   槽位选择改为逐板可命中性评估：对每块板分别计算命中时刻位置、板面法线、
//   枪口→目标射线、射线与板面交点、交点是否落在有效装甲板区域内、
//   板面与射线的夹角；在"实际可命中"的板中选择最正对枪口者，而不是简单
//   选当前最近板/固定槽位。对中心瞄准的弹道，射线必经板中心（交点检查
//   恒成立），该检查是为将来瞄准点偏移/板形参数变化保留的独立判定。
//   同时传播模型不确定度到命中点：aim_sigma 供射击门控（第十轮）。
//
// 时间口径：latency = 图像年龄 age（图像曝光→解算时刻的实测延迟）
//                      + 管道延迟估计（kExtraLeadTime，未放大）；
//   t_flight = 弹丸飞行时间；预测时刻 = 图像时刻 + latency + t_flight，
//   即弹丸实际抵达目标的时刻——不在预测里重复补偿延迟项。
//
// 坐标：muzzle/center 均为"云台原点系"（世界稳定系，x 前/y 左/z 上），
//   aim_point = 板位置 − muzzle，即枪口→命中点向量，弹道全部在枪口系计算，
//   消除"整车模式少减枪口偏移导致弹着点高 ~11cm"的坐标系不一致（审计 C3）。
//   枪口偏移只处理一次（调用方传入 muzzle 后不再叠加）。
//
// 收敛性：|g′| ≈ (r·ω + |vc|)/v₀。训练场景 ≤ (0.42+0.8)/25 ≈ 0.05 ≪ 1，
//   线性收敛，3~5 次迭代残差 <0.1 ms（离线测试给出实测收敛曲线）。
//   槽位选择在迭代中随 t 变化：仅在"两块板几乎同时正对枪口"的窄边界上
//   出现 ~12 ms 的有界振荡，物理上两板命中概率相当，可接受。
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace hit_solver {

constexpr int kMaxIterations = 5;
constexpr double kGravity = 9.81;  // m/s²，真空抛物线
// 第十轮：可命中性判据。板面与入射射线的 3D 夹角超过 kMaxImpactAngle 即
// 判为不可命中（板转到不可命中方向时不继续追踪它）；N=4 时至少一块板
// ≤45°，恒有可行板。
constexpr double kMaxImpactAngle = 1.047;  // rad = 60°
// 第十一轮：命中板身份锁定的切换迟滞。
// 逐帧独立"最小入射角"选板会在两块板同时可命中的边界带（命中时刻两块
// 板几乎同样正对枪口）反复横跳——命中点 0.3 m 跳变 → yaw 指令跳变（抽动）。
// 锁定规则：
//   - 保持当前锁定板，只要它在命中时刻仍可命中；
//   - 只有当锁定板**确实不可命中**（入射角 > kMaxImpactAngle）时立即切换；
//   - 或候选板连续 kSwitchConfirmFrames 帧比锁定板优 kSwitchHysteresis
//     以上（明确几何依据，且经过时间确认）才切换；
//   - 槽位编号 i 对应板 θ+i·2π/N，θ 连续推进时 i 是固定物理板，身份稳定。
constexpr double kSwitchHysteresis = 0.10;  // rad
constexpr int kSwitchConfirmFrames = 3;

// 命中板身份锁定状态（跨帧持久；调用方持有，第十一轮）。
struct PlateLock {
  int slot = -1;            // 当前锁定槽位；-1 = 未锁定
  int candidate = -1;       // 待确认的更优槽位
  int confirm_count = 0;    // 候选连续更优帧数
  int switch_count = 0;     // 诊断：锁定板切换总次数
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
  // ---- 第十轮：模型不确定度（RotationModel 输出，供 aim_sigma）----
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
  // 命中时刻选中板的外法线与入射射线（枪口→板）的 3D 夹角（rad）。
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

// 逐板可命中性评估（第十轮）+ 命中板身份锁定（第十一轮）：
// 命中时刻位置、板面法线、射线-板面交点、交点是否在有效装甲板区域内、
// 板面与射线夹角；锁定状态下优先保持当前板，切换必须有明确几何依据。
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
    const Eigen::Vector3d normal(std::cos(phi), std::sin(phi), 0.0);
    if (!(ray_len > 1e-6)) {
      evals[i] = {1e9, false};
      continue;
    }
    const Eigen::Vector3d d = ray / ray_len;  // 枪口→板中心的射线方向
    // 板面与射线的 3D 夹角（板外法线 vs 入射射线）。
    const double impact =
        std::acos(std::clamp(d.dot(normal), -1.0, 1.0));
    // 射线-板面交点：s = (ray·n)/(d·n)，交点 = muzzle + s·d；换算到板局部
    // 坐标检查是否落在有效装甲板区域内。对中心瞄准的弹道交点即板中心
    // （s·d = ray），板内检查恒成立——保留独立判定是为将来瞄准点偏移或
    // 弹道误差预留的门，不是摆设。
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

  // ---- 命中板身份锁定（第十一轮）----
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
          // 候选板明显更优：连续确认后才切换（防单帧噪声横跳）。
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
        // 锁定板在命中时刻确实不可命中：立即切换（明确几何依据）。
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
  // 不确定度传播（第十轮）：σ² = 2σ_C² + σ_R² + R²·(σ_θ² + (σ_ω·lead)²)。
  const double sigma_theta_hit2 =
      in.sigma_theta * in.sigma_theta +
      std::pow(in.sigma_omega * lead, 2);
  const double var = 2.0 * in.sigma_center * in.sigma_center +
                     in.sigma_radius * in.sigma_radius +
                     in.radius * in.radius * sigma_theta_hit2;
  out.aim_sigma = std::sqrt(var);
}
}  // namespace

// 第十一轮：lock 为命中板身份锁定状态（调用方持久的 PlateLock）；
// 传 nullptr 时为逐帧独立选择（纯函数，兼容离线单帧验证）。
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
    // 迭代槽位：锁定板优先（飞行时间按锁定板解算，与最终选择一致）；
    // 未锁定时取最正对枪口的板（与 select_plate 的最终选择同一判据）。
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
  // 迭代上限：线性收敛（|g′|≈0.05）下 5 次后残差已远小于 1ms，直接输出。
  fill_result(in, t, out, lock);
  out.ok = true;
  return out;
}

}  // namespace hit_solver
}  // namespace training
