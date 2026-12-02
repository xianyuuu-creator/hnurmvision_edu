#pragma once
// 双板前瞻预测与击打价值决策（基于整车统一相位模型，纯逻辑，无 ROS 依赖）。
//
// A = 当前锁定板（hit_solver::PlateLock.slot，正在攻击的板）；
// B = 按旋转方向下一个朝向枪口的板：
//       slot_B = (slot_A − sign(ω)) mod N
//     （φ 随 ω 增长，相位上落后一块的板先到达枪线：ω>0 时 slot_B=slot_A−1，
//       ω<0 时 slot_B=slot_A+1。）
// B 的位置/朝向/可见性/击打窗口全部由 RM 状态（圆心、统一相位、ω、α、
// 半径、板数）推导，不依赖 B 被检测到——B 尚在相机视野外即持续预测。
//
// 未来轨迹（以图像时刻为 0，与 hit_solver 同一时间口径）：
//   θ(t+τ) = θ_now + ω·τ + ½α·τ²                        （统一车辆相位）
//   φ_k(τ) = θ(t+τ) + k·2π/N                             （板 k 外法线水平角）
//   p_k(τ) = center + r·u(φ_k(τ))，u(φ)=(cosφ,sinφ,0)    （板 k 世界位置）
//   δ_k(τ) = wrap(φ_k(τ) − φ_gun)，φ_gun = atan2(−cy,−cx)（相对枪线方位，
//            枪在原点；|δ_k| 即命中时刻入射角的水平分量）
// 击打窗口 [open_k, close_k]：|δ_k(τ)| ≤ kMaxImpactAngle 的区间
// （与 hit_solver::kMaxImpactAngle 同门；τ 沿旋转方向最近到达，含 α 精化）。
//
// 每发预期收益（决策口径，忽略重力）：
//   lead = latency + τ_fire + t_flight
//   t_flight = |p_k(latency+τ_fire) − muzzle| / v₀
//   σ_aim(lead)² = 2σ_C² + σ_r² + r²·(σ_θ² + (σ_ω·lead)²)   （与 hit_solver 同式）
//   P_hit = [|δ_k(lead)| ≤ δ_max] · erf(w·cosδ / (2√2σ)) · erf(h / (2√2σ))
//         （cosδ 为朝向投影的有效击打宽度）
//   V_k(τ_fire) = P_hit / (t_flight + t_fire_interval)
//
// 真正命中时刻（earliest_fire，单调定点迭代）：开火延迟 fire_delay 必须
// 满足 1) fire_delay ≥ t_turn（云台完成转向后才开火，t_turn 按预计命中点
// 方位、即考虑目标在预测期间的旋转）；2) lead_hit = latency + fire_delay
// + t_flight ∈ [open_B, close_B]（弹丸命中时刻落在击打窗口内，与
// shot_value 同一时间口径）。飞行时间、命中点与转向时间相互关联；转向
// 完成后已错过窗口 → B 不可行。
//
// 提前接管（全板并行收益比较 + 滞回 + 切换冷却）：攻击 A 期间每帧对全部
// N 个槽位并行计算击打窗口、云台转向时间、最早可行开火时间、飞行时间与
// 命中时刻、命中概率，候选不限于固定下一槽位。综合评分选出最佳候选 k*：
//   score_k = P_k·(t_turn_k − lead_k)   （命中概率 ×（转向成本 − 实际命中
//     时刻）——命中概率越高、转向越省、命中越早的板得分越高；几何上 k*
//     即下一块朝向枪口的板，但不依赖固定槽位关系，ω 反向/N≠4 自动成立）
// 切换判定（逐发收益 + 时间成本）：
//   gain = P_k*·(close_A + t_turn_k* − lead_k*)/t_fire
//        （提前转向 k* 相对"等 A 出窗再切换"多得的期望命中发数）
//   n_A  = P_A·(close_A − lead_A)/t_fire
//        （继续打 A 的剩余期望有效发数 = 放弃当前目标的机会成本）
//   （收益条件）gain − n_A ≥ kSwitchHitMargin，连续 kConfirm 帧，且不在
//     切换冷却期内——不等 A 完全失去击打机会，净收益为正即提前接管；
//   （紧急条件）A 已不可行（命中时刻越过击打窗口）→ 立即切换到最早命中
//     的候选，不受冷却限制；
//   成功切换后进入 PREVIEW 并启动 kSwitchCooldown 冷却：冷却期内保持当前
//   目标，不因短暂收益波动反复切板。
//   PREVIEW：调用方以固定槽位解把云台提前转向 k* 的命中点（此时开火被
//   可行门挡住），k* 进入窗口（feasible）后转 ATTACK。
// 旋转方向单调 → 只向前切板，结构上不存在反复横跳；净收益余量、连续
// 确认与切换冷却吸收价值估计噪声。
//
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_value {

// ---- 决策与切换参数（集中配置，勿散落硬编码）----
constexpr double kMaxImpactAngle = 1.047;   // rad = 60°，与 hit_solver 同门
constexpr double kPlateWidth = 0.140;       // m，标准小装甲板宽
constexpr double kPlateHeight = 0.060;      // m，板高
constexpr double kGimbalMaxYawRate = 2.5;   // rad/s，云台运动能力（规划口径，保守）
constexpr double kFireInterval = 0.10;      // s，仿真器 FIRE 上限 10 Hz
constexpr double kMinPlanningOmega = 0.8;   // rad/s，低于它不提前规划（选择器 CA 门同源）
constexpr double kMaxPlanningOmegaSigma = 0.15;  // rad/s，σ_ω 超过不规划（RM 不可信）
constexpr double kSwitchHitMargin = 0.02;    // 发，提前切换所需的最小期望净收益
constexpr int kSwitchConfirmFrames = 3;          // 收益条件连续确认帧数
constexpr double kSwitchCooldown = 0.30;         // s，切换冷却：冷却期内不因收益波动再切板
constexpr int kFirePlanIterations = 8;           // earliest_fire 单调定点迭代上限

struct Input {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d muzzle = Eigen::Vector3d::Zero();
  double theta_now = 0.0;   // 统一车辆相位（图像时刻）
  double omega = 0.0;       // rad/s
  double alpha = 0.0;       // rad/s²
  double radius = 0.21;     // m
  int plate_count = 4;
  double sigma_center = 0.0;
  double sigma_radius = 0.0;
  double sigma_theta = 0.0;
  double sigma_omega = 0.0;
  double bullet_speed = 0.0;
  double latency = 0.0;     // s = 图像年龄 + 管道延迟（与 hit_solver::Input.latency 同口径）
  int locked_slot = -1;     // 正在攻击的板 A（hit_solver::PlateLock.slot）
  double gimbal_bearing_rad = 0.0;  // 云台当前指向（世界系方位，枪线方向）
  double dt_s = 0.0;        // 距上次 update 的帧间隔（切换冷却计时用）
};

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

inline double phase_at(const Input& in, double lead) {
  return in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead;
}

inline double plate_angle(const Input& in, int slot, double lead) {
  return phase_at(in, lead) + slot * 2.0 * kPi / in.plate_count;
}

inline Eigen::Vector3d plate_position(const Input& in, int slot, double lead) {
  const double phi = plate_angle(in, slot, lead);
  return in.center + in.radius * Eigen::Vector3d(std::cos(phi), std::sin(phi), 0.0);
}

// 枪（云台原点）→ 车心的方位。
inline double gun_bearing(const Input& in) {
  return std::atan2(-in.center.y(), -in.center.x());
}

// 板 slot 在 lead 时刻相对枪线的朝向差（带符号）。
inline double plate_delta(const Input& in, int slot, double lead) {
  return wrap_pi(plate_angle(in, slot, lead) - gun_bearing(in));
}

// 下一块朝向枪口的板（槽位推导公式）：slot_B = (slot_A − sign(ω)) mod N。
inline int next_slot(const Input& in, int slot_a) {
  const int n = in.plate_count > 0 ? in.plate_count : 4;
  const int dir = in.omega > 0 ? 1 : -1;
  return ((slot_a - dir) % n + n) % n;
}

// 相位从 phi0 沿旋转方向到达 target 所需时间（含 α 的牛顿精化，τ ≥ 0）。
inline double time_to_phase(double phi0, double omega, double alpha,
                            double target) {
  double delta = wrap_pi(target - phi0);
  if (omega > 0.0 && delta < 0.0) delta += 2.0 * kPi;
  if (omega < 0.0 && delta > 0.0) delta -= 2.0 * kPi;
  double tau = delta / omega;
  for (int i = 0; i < 3; ++i) {  // 牛顿精化 g(τ)=wrap(φ0+ωτ+½ατ²−target)
    const double g =
        wrap_pi(phi0 + omega * tau + 0.5 * alpha * tau * tau - target);
    const double gp = omega + alpha * tau;
    if (std::abs(gp) < 1e-9) break;
    tau -= g / gp;
  }
  if (!(tau >= 0.0) || !std::isfinite(tau)) tau = 0.0;
  return tau;
}

struct Window {
  bool ok = false;
  double open = 0.0;   // 相对当前帧，板进入可击打扇区（已在窗口内则为 0）
  double close = 0.0;  // 离开可击打扇区
};

// 板 slot 的击打窗口：|δ(τ)| ≤ kMaxImpactAngle；进入侧 = 旋转方向上游。
inline Window hit_window(const Input& in, int slot) {
  Window w;
  if (!(std::abs(in.omega) > 1e-9)) return w;
  const double phi_gun = gun_bearing(in);
  const double phi0 = plate_angle(in, slot, 0.0);
  const double side = in.omega > 0.0 ? 1.0 : -1.0;
  // 本圈窗口边沿：进入侧 δ=−side·δ_max，离开侧 δ=+side·δ_max。
  double tau_open = time_to_phase(phi0, in.omega, in.alpha,
                                  phi_gun - side * kMaxImpactAngle);
  const double tau_close = time_to_phase(phi0, in.omega, in.alpha,
                                         phi_gun + side * kMaxImpactAngle);
  // 当前已在窗口内：本圈进入事件发生在过去，开窗时刻取 0。
  if (std::abs(wrap_pi(phi0 - phi_gun)) <= kMaxImpactAngle) tau_open = 0.0;
  if (!(tau_close >= tau_open)) return w;  // 数值异常
  w.ok = true;
  w.open = tau_open;
  w.close = tau_close;
  return w;
}

struct ShotValue {
  bool feasible = false;
  double p_hit = 0.0;
  double t_flight = 0.0;
  double value = 0.0;
  double lead_hit = 0.0;
};

// τ_fire 时刻（相对当前帧）开火打 slot 的每发预期收益（决策口径）。
inline ShotValue shot_value(const Input& in, int slot, double fire_delay) {
  ShotValue v;
  if (!(in.bullet_speed > 0.0)) return v;
  const Eigen::Vector3d aim =
      plate_position(in, slot, in.latency + fire_delay) - in.muzzle;
  const double t_flight = aim.norm() / in.bullet_speed;
  if (!(t_flight > 0.0)) return v;
  const double lead = in.latency + fire_delay + t_flight;
  const double delta = plate_delta(in, slot, lead);
  if (std::abs(delta) > kMaxImpactAngle) return v;  // 命中时刻已出窗口
  const double sigma2 = 2.0 * in.sigma_center * in.sigma_center +
                        in.sigma_radius * in.sigma_radius +
                        in.radius * in.radius *
                            (in.sigma_theta * in.sigma_theta +
                             std::pow(in.sigma_omega * lead, 2));
  const double sigma = std::sqrt(std::max(sigma2, 1e-12));
  // 朝向投影的有效击打宽度 × 板高，按 σ_aim 的高斯命中概率。
  const double w_eff = kPlateWidth * std::cos(delta);
  const double py = std::erf(w_eff / (2.0 * std::sqrt(2.0) * sigma));
  const double pz = std::erf(kPlateHeight / (2.0 * std::sqrt(2.0) * sigma));
  v.feasible = true;
  v.p_hit = py * pz;
  v.t_flight = t_flight;
  v.value = v.p_hit / (t_flight + kFireInterval);
  v.lead_hit = lead;
  return v;
}

// B 的最早可行开火计划（迭代求解，见文件头注释的"真正命中时刻"）。
struct FirePlan {
  bool feasible = false;   // 转向完成后命中时刻仍在击打窗口内
  double t_turn = 0.0;     // s，云台转向耗时（基于预计命中点方位）
  double fire_delay = 0.0; // s，距离当前帧的实际开火延迟
  double lead_hit = 0.0;   // s，弹丸命中时刻（图像时刻起算，与窗口同口径）
  double t_flight = 0.0;   // s，弹丸飞行时间
};

// 约束：fire_delay ≥ t_turn（云台完成转向后才开火）；
//       lead_hit = latency + fire_delay + t_flight ∈ [w.open, w.close]
//       （命中时刻落在击打窗口内）。
// t_flight、命中点与 t_turn 相互关联：单调定点迭代（fire_delay 只增不减）
// 至收敛；转向完成后已错过窗口 → feasible=false。
inline FirePlan earliest_fire(const Input& in, int slot, const Window& w) {
  FirePlan plan;
  if (!w.ok || !(in.bullet_speed > 0.0) ||
      !std::isfinite(in.gimbal_bearing_rad)) {
    return plan;
  }
  double fire_delay = 0.0;
  double t_flight = 0.0;
  double t_turn = 0.0;
  double lead_hit = 0.0;
  for (int i = 0; i < kFirePlanIterations; ++i) {
    // 飞行时间与命中时刻（开火延迟口径）。
    const Eigen::Vector3d aim =
        plate_position(in, slot, in.latency + fire_delay) - in.muzzle;
    t_flight = aim.norm() / in.bullet_speed;
    if (!(t_flight > 0.0)) return plan;
    lead_hit = in.latency + fire_delay + t_flight;
    // 转向目标 = 预计命中点方位（考虑目标在预测期间的旋转）。
    const Eigen::Vector3d hit_aim =
        plate_position(in, slot, lead_hit) - in.muzzle;
    const double bearing = std::atan2(hit_aim.y(), hit_aim.x());
    t_turn = std::abs(wrap_pi(bearing - in.gimbal_bearing_rad)) /
             kGimbalMaxYawRate;
    // 两个约束合并：fire_delay ≥ max(t_turn, w.open − latency − t_flight)。
    const double required =
        std::max(t_turn, w.open - in.latency - t_flight);
    if (required <= fire_delay + 1e-6) break;  // 收敛
    fire_delay = required;
  }
  plan.t_turn = t_turn;
  plan.fire_delay = fire_delay;
  plan.lead_hit = lead_hit;
  plan.t_flight = t_flight;
  plan.feasible = fire_delay + 1e-6 >= t_turn &&
                  lead_hit >= w.open && lead_hit <= w.close;
  return plan;
}

class DualPlateDecision {
 public:
  enum class Phase {
    NONE,     // 无锁定 / 模型不可信：不规划，交回现有选板逻辑
    ATTACK,   // 攻击锁定板 A；每帧评估是否提前接管 B
    PREVIEW,  // 提前接管：瞄准 B 的命中点（开火被可行门挡住），等 B 进窗口
  };

  void reset() {
    phase_ = Phase::NONE;
    target_slot_ = -1;
    confirm_ = 0;
    last_dir_ = 0;
    last_net_gain_ = 0.0;
    cooldown_left_ = 0.0;
    last_evaluated_ = 0;
  }
  Phase phase() const { return phase_; }
  int target_slot() const { return target_slot_; }
  double last_net_gain() const { return last_net_gain_; }  // gain − n_A（发，诊断）
  double cooldown_left() const { return cooldown_left_; }  // s，冷却剩余（诊断）
  int last_evaluated() const { return last_evaluated_; }   // 本帧并行评估的槽位数（诊断）

  // 每帧调用（RM 接管中）。PREVIEW 时调用方应以 target_slot 的固定槽位
  // 解接管瞄准并锁定该槽位；ATTACK 时沿用现有 hit_solver 选板解。
  Phase update(const Input& in) {
    last_net_gain_ = 0.0;
    last_evaluated_ = 0;
    // 基础门：无锁定 / |ω| 过低 / σ_ω 过大 → 不规划。
    if (in.locked_slot < 0 || std::abs(in.omega) < kMinPlanningOmega ||
        in.sigma_omega > kMaxPlanningOmegaSigma) {
      reset();
      return phase_;
    }
    const int dir = in.omega > 0 ? 1 : -1;
    if (last_dir_ != 0 && last_dir_ != dir) reset();  // ω 反向：状态作废
    if (phase_ == Phase::NONE) {
      phase_ = Phase::ATTACK;
      target_slot_ = in.locked_slot;
      last_dir_ = dir;
      return phase_;
    }
    // 切换冷却计时：成功切换后保持当前目标，不因短暂收益波动再切板。
    if (cooldown_left_ > 0.0) {
      cooldown_left_ =
          std::max(0.0, cooldown_left_ - std::max(in.dt_s, 0.0));
    }
    const bool in_cooldown = cooldown_left_ > 0.0;

    if (phase_ == Phase::ATTACK) {
      target_slot_ = in.locked_slot;  // 跟随锁定（选板安全网切板后重同步）
      const int n = in.plate_count > 0 ? in.plate_count : 4;
      last_evaluated_ = n;  // 本帧对全部 N 个槽位做并行评估

      // ---- 1) 全板并行预测：每帧对全部 N 个槽位独立计算击打窗口、
      //      云台转向时间、最早可行开火时间、飞行时间与命中时刻、命中
      //      概率（复用 hit_window / earliest_fire / shot_value），候选
      //      不限于固定下一槽位。----
      struct Cand {
        double lead = 0.0;    // s，实际命中时刻
        double t_turn = 0.0;  // s，云台转向时间
        double p_hit = 0.0;   // 命中概率
        double score = 0.0;   // 综合评分
        bool feasible = false;
      };
      Cand cand[8];
      const Window wa = hit_window(in, in.locked_slot);
      const FirePlan plan_a = earliest_fire(in, in.locked_slot, wa);
      const ShotValue va = shot_value(in, in.locked_slot, plan_a.fire_delay);
      const double lead_a = plan_a.lead_hit;
      // A 剩余窗口的期望有效发数（继续打 A 的收益 = 放弃它的机会成本）。
      const double n_a =
          va.p_hit * std::max(0.0, (wa.close - lead_a) / kFireInterval);
      int best = -1;      // 正常候选：可行且综合评分最高
      int fallback = -1;  // 紧急兜底：全部不可行时取最早命中者
      double fallback_lead = 1e18;
      for (int k = 0; k < n; ++k) {
        if (k == in.locked_slot) continue;
        const Window wk = hit_window(in, k);
        const FirePlan pk = earliest_fire(in, k, wk);
        const ShotValue vk = shot_value(in, k, pk.fire_delay);
        cand[k] = {pk.lead_hit, pk.t_turn, vk.p_hit, 0.0,
                   pk.feasible && vk.feasible};
        if (pk.lead_hit < fallback_lead) {
          fallback_lead = pk.lead_hit;
          fallback = k;
        }
        if (!cand[k].feasible) continue;
        // 综合评分 = 预计命中收益 ×（转向成本 − 实际命中时刻）：命中概率
        // 越高、转向越省、实际命中越早的板得分越高。
        cand[k].score = vk.p_hit * (pk.t_turn - pk.lead_hit);
        if (best < 0 || cand[k].score > cand[best].score) best = k;
      }

      // 提前转向 k* 多得的期望命中（发）：k* 的最早命中相对"等 A 出窗后
      // 再切换"的提前量 × 命中概率 / 发射间隔。
      const double gain =
          best >= 0
              ? cand[best].p_hit *
                    (wa.close + cand[best].t_turn - cand[best].lead) /
                    kFireInterval
              : 0.0;
      last_net_gain_ = best >= 0 ? gain - n_a : 0.0;  // 净收益（发）

      // 紧急：A 失效/无法击打（不受冷却限制）。
      const bool cutoff = !plan_a.feasible || !va.feasible;
      // 收益：提前转向的期望净收益 ≥ 余量发数（冷却期内抑制）。
      const bool worth = !in_cooldown && best >= 0 &&
                         last_net_gain_ >= kSwitchHitMargin;
      if (cutoff || worth) {
        const int next = best >= 0 ? best : fallback;
        if (next >= 0 && (cutoff || ++confirm_ >= kSwitchConfirmFrames)) {
          phase_ = Phase::PREVIEW;
          target_slot_ = next;
          confirm_ = 0;
          cooldown_left_ = kSwitchCooldown;  // 成功切换 → 启动冷却
        }
      } else {
        confirm_ = 0;
      }
    } else {  // PREVIEW：等 k* 进入可击打窗口 → 转为攻击（k* 即新 A）
      const ShotValue vb = shot_value(in, target_slot_, 0.0);
      if (vb.feasible) phase_ = Phase::ATTACK;
    }
    return phase_;
  }

 private:
  Phase phase_ = Phase::NONE;
  int target_slot_ = -1;
  int confirm_ = 0;
  int last_dir_ = 0;
  double last_net_gain_ = 0.0;
  double cooldown_left_ = 0.0;  // s，切换冷却剩余时间
  int last_evaluated_ = 0;      // 本帧并行评估的槽位数（诊断）
};

}  // namespace plate_value
}  // namespace training
