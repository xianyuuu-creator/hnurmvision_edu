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
// 云台转向成本：t_turn = |Δbearing| / kGimbalMaxYawRate；B 的最早可发射
// 时刻 τ_B = max(0, open_B − t_turn)——转向期间不产生命中，成本进入 τ_B。
//
// 提前接管（逐发收益 + 滞回）：攻击 A 期间每帧比较"下一发打 A"与
// "下一发打 B"：
//   （收益条件）V_B(τ_B) − V_A(0) ≥ kSwitchValueMargin，连续 kConfirm 帧；
//   （截止条件）A 的下一发已不可行（命中时刻越过击打窗口）→ 立即切换；
//   切换后进入 PREVIEW：调用方以固定槽位解把云台提前转向 B 的命中点
//   （此时开火被可行门挡住），B 进入窗口（feasible）后转 ATTACK。
// 旋转方向单调 → 只向前切板，结构上不存在 A/B 反复横跳；margin 与连续
// 确认吸收价值估计噪声。
//
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_value {

constexpr double kMaxImpactAngle = 1.047;   // rad = 60°，与 hit_solver 同门
constexpr double kPlateWidth = 0.140;       // m，标准小装甲板宽
constexpr double kPlateHeight = 0.060;      // m，板高
constexpr double kGimbalMaxYawRate = 2.5;   // rad/s，云台运动能力（规划口径，保守）
constexpr double kFireInterval = 0.10;      // s，仿真器 FIRE 上限 10 Hz
constexpr double kMinPlanningOmega = 0.8;   // rad/s，低于它不提前规划（选择器 CA 门同源）
constexpr double kMaxPlanningOmegaSigma = 0.15;  // rad/s，σ_ω 超过不规划（RM 不可信）
constexpr double kSwitchValueMargin = 0.35;      // 切换收益滞回余量（V 单位）
constexpr int kSwitchConfirmFrames = 3;          // 连续确认帧数（与 PlateLock 同语义）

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

// 云台从当前指向转到 B 窗口开启时命中点的转向时间。
inline double turn_time(const Input& in, int b_slot, const Window& wb) {
  if (!wb.ok) return 0.0;
  const Eigen::Vector3d aim =
      plate_position(in, b_slot, in.latency + wb.open) - in.muzzle;
  const double bearing = std::atan2(aim.y(), aim.x());
  const double dyaw = std::abs(wrap_pi(bearing - in.gimbal_bearing_rad));
  return dyaw / kGimbalMaxYawRate;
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
    last_margin_ = 0.0;
  }
  Phase phase() const { return phase_; }
  int target_slot() const { return target_slot_; }
  double last_margin() const { return last_margin_; }  // V_B − V_A（诊断）

  // 每帧调用（RM 接管中）。PREVIEW 时调用方应以 target_slot 的固定槽位
  // 解接管瞄准并锁定该槽位；ATTACK 时沿用现有 hit_solver 选板解。
  Phase update(const Input& in) {
    last_margin_ = 0.0;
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
    const int b_slot = next_slot(in, in.locked_slot);

    if (phase_ == Phase::ATTACK) {
      target_slot_ = in.locked_slot;  // 跟随锁定（选板安全网切板后重同步）
      const ShotValue va = shot_value(in, in.locked_slot, 0.0);
      const Window wb = hit_window(in, b_slot);
      if (!wb.ok) return phase_;
      // 云台转向成本 → B 的最早可发射时刻（转向期间无命中）。
      const double t_turn = turn_time(in, b_slot, wb);
      const double fire_b = std::max(0.0, wb.open - t_turn);
      const ShotValue vb = shot_value(in, b_slot, fire_b);
      last_margin_ = vb.value - va.value;
      const bool cutoff = !va.feasible;  // A 的下一发已不可行
      const bool worth = vb.feasible && last_margin_ >= kSwitchValueMargin;
      if (cutoff || worth) {
        if (cutoff || ++confirm_ >= kSwitchConfirmFrames) {
          phase_ = Phase::PREVIEW;
          target_slot_ = b_slot;
          confirm_ = 0;
        }
      } else {
        confirm_ = 0;
      }
    } else {  // PREVIEW：等 B 进入可击打窗口 → 转为攻击（B 即新 A）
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
  double last_margin_ = 0.0;
};

}  // namespace plate_value
}  // namespace training
