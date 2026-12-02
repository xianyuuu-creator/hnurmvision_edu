#pragma once
// 预测换板算法（基于整车统一相位模型，纯逻辑，无 ROS 依赖）。
//
// 思路：攻击前板 A 的同时，用统一相位模型预测旋转方向上的后板 B：
//   θ(t) = θ_now + ω·t + ½α·t²                      （车辆相位，与板位角区分）
//   φ_k(t) = θ(t) + k·2π/N                          （板 k 外法线水平角）
//   p_k(t) = center + r·u(φ_k(t))，u(φ)=(cosφ,sinφ,0)
//   后板槽位：slot_B = (slot_A − sign(ω)) mod N（相位落后一块的板先到枪线）
//
// 云台转动时间迭代：B 在转动期间仍在旋转，目标角取决于转动时间、转动
// 时间又取决于目标角——
//   T_g^(0) 由当前 B 方位差 / 最大速度估计；
//   T_g^(k+1) = gimbal_time(θ_start, p_B(T_g^(k) + 弹道提前量))
// 单轴运动按梯形/三角速度剖面（限最大角速度 + 最大角加速度，两轴取
// max）；启动角取"等待期云台持续跟踪 A"的预测指向（A 在启动时刻的瞄准
// 角），不直接用当前反馈角。直到 |ΔT_g| ≤ eps 或迭代上限。
//
// 最晚启动时刻（确定性算法，无价值函数）：对候选启动延迟 τ 按完整时间轴
//   t_fire_B = τ + T_g(τ) + 实际系统延迟
//   t_hit_B  = t_fire_B + T_flight_B
// （T_g 由转动时间迭代给出、启动角 = A 在 τ 时刻的瞄准角——等待期云台
// 持续追踪 A；T_launch 含于 latency、T_flight 由弹道解给出）。候选 τ 的
// 可行性 = 命中时刻 t_hit_B 落在 B 的有效攻击窗口内且命中点在装甲板有效
// 范围内（solve_slot 的 feasible：射线交点 + 板边界 + 朝向 + 入射角门）。
// 固定步长升序扫描全部可行候选，取**最大的 τ**（最晚启动云台转向的时刻，
// 等待期 A 的可行射击机会被最大化），并在最晚可行点与首个不可行点之间
// 细化搜索。不使用 P_hit 加权或经验角度阈值。
//
// 执行：启动前正常攻击 A（固定槽位弹道解，按真实射击周期执行 A 的可行
// 射击）；到启动时机（τ* 接近零、连续 kStartConfirmFrames 帧确认——确认
// 提前量计入 τ*）锁定 B，固定物理槽位身份；云台连续转向 B 的预测位置
// （每帧以 fire_offset = 剩余转动时间重新弹道解算，不追逐启动时刻的旧
// 位置）；到达（反馈对准 B 命中点）后重新解算 B 弹道，满足开火条件立即
// 射击。切换启动后进入 kSwitchCooldown 冷却（防振荡；旋转单调下下一块
// 板的切换时机远晚于冷却期，正常不触发）。紧急条件（A 命中时刻已不可行）
// 不受确认与冷却限制。切换状态显式（ATTACK / TURNING），切换期间原选板
// 逻辑不介入、目标槽位不跳变。
//
#include "hit_solver.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_value {

// ---- 预测换板参数（集中配置，勿散落硬编码）----
constexpr double kMaxImpactAngle = 1.047;     // rad = 60°，与 hit_solver 同门
constexpr double kPlateWidth = 0.140;         // m，标准小装甲板宽
constexpr double kPlateHeight = 0.060;        // m，板高
constexpr double kGimbalMaxYawRate = 2.5;     // rad/s，云台 yaw 最大角速度（规划口径）
constexpr double kGimbalMaxPitchRate = 2.0;   // rad/s，云台 pitch 最大角速度
constexpr double kGimbalMaxAccel = 15.0;      // rad/s²，云台最大角加速度（规划口径）
constexpr int kTurnIterations = 12;           // 转动时间迭代上限
constexpr double kTurnConvergeEps = 1e-3;     // s，转动时间收敛门
constexpr double kSwitchSearchMaxTau = 1.5;   // s，启动时机搜索上界
constexpr double kSwitchSearchStep = 0.05;    // s，启动时机扫描步长
constexpr int kSwitchPlanMaxRefine = 12;      // F(τ)=0 二分精化上限
constexpr double kArrivalAlignTol = 0.05;     // rad，到达判定（反馈与目标方位差）
constexpr double kArrivalPitchTol = 0.03;     // rad，到达判定（俯仰差）
constexpr int kStartConfirmFrames = 3;        // 启动切换需连续满足的帧数（防抖动）
constexpr double kSwitchCooldown = 0.30;      // s，切换冷却（防振荡；紧急切换不受限）
constexpr double kMinPlanningOmega = 0.8;     // rad/s，|ω| 下限（选择器 CA 门同源）
constexpr double kMaxPlanningOmegaSigma = 0.15;  // rad/s，σ_ω 超过不规划（RM 不可信）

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
  double gimbal_bearing_rad = 0.0;  // 云台当前指向（世界系方位，枪线方向）
  double gimbal_pitch_rad = 0.0;    // 云台当前仰角（世界口径，solve_slot.pitch_angle 同）
};

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

// ---- 车辆相位 / 板几何（与 hit_solver 同一时间口径：lead 从图像时刻起算）----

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

// 下一块朝向枪口的板（槽位推导）：slot_B = (slot_A − sign(ω)) mod N。
inline int next_slot(const Input& in, int slot_a) {
  const int n = in.plate_count > 0 ? in.plate_count : 4;
  const int dir = in.omega > 0 ? 1 : -1;
  return ((slot_a - dir) % n + n) % n;
}

// plate_value::Input → hit_solver::Input（字段同口径）。
inline hit_solver::Input to_hs(const Input& in) {
  hit_solver::Input hs;
  hs.muzzle = in.muzzle;
  hs.center = in.center;
  hs.center_velocity.setZero();
  hs.radius = in.radius;
  hs.theta_now = in.theta_now;
  hs.omega = in.omega;
  hs.alpha = in.alpha;
  hs.plate_count = in.plate_count;
  hs.bullet_speed = in.bullet_speed;
  hs.latency = in.latency;
  hs.sigma_center = in.sigma_center;
  hs.sigma_radius = in.sigma_radius;
  hs.sigma_theta = in.sigma_theta;
  hs.sigma_omega = in.sigma_omega;
  return hs;
}

// ---- 云台运动模型（梯形/三角速度剖面，限最大速度与加速度）----

// 单轴最短转动时间（静止起步）。
inline double axis_turn_time(double delta, double v_max, double a_max) {
  delta = std::abs(delta);
  if (!(delta > 0.0)) return 0.0;
  if (!(v_max > 0.0 && a_max > 0.0)) return 1e9;
  const double d_full = v_max * v_max / a_max;  // 加速+减速全程覆盖的距离
  if (delta < d_full) return 2.0 * std::sqrt(delta / a_max);  // 三角剖面
  return 2.0 * v_max / a_max + (delta - d_full) / v_max;      // 梯形剖面
}

// 双轴（yaw + pitch）同时转动：取两轴最长时间；yaw 走最短圆周路径。
inline double gimbal_turn_time(double yaw0, double pitch0, double yaw1,
                               double pitch1) {
  const double ty = axis_turn_time(wrap_pi(yaw1 - yaw0), kGimbalMaxYawRate,
                                   kGimbalMaxAccel);
  const double tp = axis_turn_time(pitch1 - pitch0, kGimbalMaxPitchRate,
                                   kGimbalMaxAccel);
  return std::max(ty, tp);
}

// ---- 有效可击打面积（实际尺寸 × 入射角投影 × 射线-板面有效边界）----

// 板 slot 在 lead 时刻的有效可击打面积（m²）。复用 hit_solver::eval_plate：
// 3D 入射角 + 射线-板面交点落在板内（有效边界），非仅法线夹角。
inline double effective_area(const hit_solver::Input& hs, int slot,
                             double lead) {
  double impact = 0.0;
  bool inter_ok = false;
  hit_solver::eval_plate(hs, lead, slot, hs.muzzle, &impact, &inter_ok);
  if (!inter_ok || impact > kMaxImpactAngle) return 0.0;
  return kPlateWidth * kPlateHeight * std::cos(impact);
}

// ---- 云台转动时间迭代（本轮核心）----

struct TurnPlan {
  bool ok = false;           // 迭代收敛
  double t_turn = 0.0;       // s，从启动角到目标的转动时间
  double yaw_target = 0.0;   // rad，到达后瞄准方位（世界系 bearing）
  double pitch_target = 0.0; // rad，到达后仰角（solve_slot.pitch_angle 口径）
  double lead_hit = 0.0;     // 到达后立即开火的命中时刻（lead 口径，
                             // 即 t_hit = τ + T_g + T_launch + T_flight）
};

// 从 (start_yaw, start_pitch) 出发、以 fire_offset 为额外开火延迟（= 启动
// 等待 τ），转向 slot 板的最短时间。B 在转动期间继续旋转：目标角按
// "到达后立即开火"的弹道命中点计算（solve_slot(fire_offset + T_g)），
// 与转动时间相互耦合，迭代至收敛。
inline TurnPlan turn_plan(const Input& in, const hit_solver::Input& hs,
                          int slot, double start_yaw, double start_pitch,
                          double fire_offset) {
  TurnPlan tp;
  // 初值：当前时刻 B 方位差 / 最大 yaw 速度。
  const Eigen::Vector3d p0 = plate_position(in, slot, in.latency + fire_offset);
  const double bearing0 =
      std::atan2(p0.y() - in.muzzle.y(), p0.x() - in.muzzle.x());
  double t = std::abs(wrap_pi(bearing0 - start_yaw)) / kGimbalMaxYawRate;
  bool converged = false;
  for (int i = 0; i < kTurnIterations; ++i) {
    const hit_solver::Result r =
        hit_solver::solve_slot(hs, slot, fire_offset + t);
    if (!r.ok) return tp;
    const double yaw_t = std::atan2(r.aim_point.y(), r.aim_point.x());
    const double pitch_t = r.pitch_angle;
    const double t_new = gimbal_turn_time(start_yaw, start_pitch, yaw_t, pitch_t);
    if (std::abs(t_new - t) <= kTurnConvergeEps) {
      t = t_new;
      converged = true;
      break;
    }
    t = t_new;
  }
  if (!converged) return tp;
  const hit_solver::Result r =
      hit_solver::solve_slot(hs, slot, fire_offset + t);
  if (!r.ok) return tp;
  tp.ok = true;
  tp.t_turn = t;
  tp.yaw_target = std::atan2(r.aim_point.y(), r.aim_point.x());
  tp.pitch_target = r.pitch_angle;
  tp.lead_hit = r.lead_time;  // t_hit = τ + T_g + T_launch + T_flight
  return tp;
}

// ---- 反求最佳启动时机 ----

struct SwitchPlan {
  bool ok = false;
  double start_delay = 0.0;  // s，从现在到启动转动的等待
  double t_turn = 0.0;       // s，启动后的云台转动时间
  double area_a = 0.0;       // m²，到达时刻 A 有效面积
  double area_b = 0.0;       // m²，到达时刻 B 有效面积
};

// 最晚可行启动时机：固定步长升序扫描全部候选 τ，记录最后一个满足
// "t_hit_B 落在 B 有效窗口内且命中点在板有效范围内"的 τ；在最晚可行点
// 与首个不可行点之间二分细化，取最晚可行 τ*（等待期 A 的射击机会最大
// 化）。不使用 P_hit 加权或经验角度阈值。
inline SwitchPlan plan_switch(const Input& in, const hit_solver::Input& hs,
                              int slot_a, int slot_b, double gimbal_yaw,
                              double gimbal_pitch) {
  SwitchPlan out;
  // 候选 τ 的可行性：启动角 = A 在 τ 时刻的瞄准角（等待期跟踪 A），
  // 转动时间迭代 → 命中时刻 t_hit_B = solve_slot(B, τ+T_g).lead_time，
  // 要求命中点在板有效范围内且落在 B 的有效攻击窗口内。
  auto feasible_at = [&](double tau) -> bool {
    double y0 = gimbal_yaw;
    double p0 = gimbal_pitch;
    const hit_solver::Result ra = hit_solver::solve_slot(hs, slot_a, tau);
    if (ra.ok) {
      y0 = std::atan2(ra.aim_point.y(), ra.aim_point.x());
      p0 = ra.pitch_angle;
    }
    const TurnPlan tp = turn_plan(in, hs, slot_b, y0, p0, tau);
    if (!tp.ok) return false;
    const hit_solver::Result rb =
        hit_solver::solve_slot(hs, slot_b, tau + tp.t_turn);
    return rb.ok && rb.feasible;
  };
  // 扫描：t_hit 随 τ 单调增，可行集为一段区间；越过最晚可行点即停止。
  double last_ok = -1.0;
  bool found = false;
  for (double tau = 0.0; tau <= kSwitchSearchMaxTau + 1e-9;
       tau += kSwitchSearchStep) {
    if (feasible_at(tau)) {
      last_ok = tau;
      found = true;
    } else if (found) {
      break;
    }
  }
  if (!found) return out;
  // 细化：最晚可行点与首个不可行点之间二分。
  double lo = last_ok;
  double hi = std::min(last_ok + kSwitchSearchStep, kSwitchSearchMaxTau);
  for (int i = 0; i < kSwitchPlanMaxRefine; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (feasible_at(mid)) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  // 以 τ* 重算最终计划（启动角/转动时间/命中时刻/面积诊断）。
  {
    double y0 = gimbal_yaw;
    double p0 = gimbal_pitch;
    const hit_solver::Result ra = hit_solver::solve_slot(hs, slot_a, lo);
    if (ra.ok) {
      y0 = std::atan2(ra.aim_point.y(), ra.aim_point.x());
      p0 = ra.pitch_angle;
    }
    const TurnPlan tp = turn_plan(in, hs, slot_b, y0, p0, lo);
    if (!tp.ok) return out;
    out.ok = true;
    out.start_delay = lo;
    out.t_turn = tp.t_turn;
    out.area_b = effective_area(hs, slot_b, tp.lead_hit);
    out.area_a = effective_area(hs, slot_a, tp.lead_hit);
  }
  return out;
}

// ---- 预测换板状态机 ----

class SwitchController {
 public:
  enum class Phase {
    IDLE,     // 未锁定 / RM 不可信：交回调用方重新选板
    ATTACK,   // 攻击 A；每帧反求最佳启动时机
    TURNING,  // 已锁定 B：云台连续转向 B 的预测位置（原选板逻辑不介入）
  };

  void reset() {
    phase_ = Phase::IDLE;
    slot_a_ = -1;
    slot_b_ = -1;
    last_dir_ = 0;
    turn_rem_ = 0.0;
    start_confirm_ = 0;
    cooldown_left_ = 0.0;
  }
  void set_locked(int slot) {
    if (slot < 0) return;
    slot_a_ = slot;
    slot_b_ = -1;
    phase_ = Phase::ATTACK;
    turn_rem_ = 0.0;
    start_confirm_ = 0;
    cooldown_left_ = 0.0;
  }
  bool locked() const { return slot_a_ >= 0 && phase_ != Phase::IDLE; }
  Phase phase() const { return phase_; }
  int slot_a() const { return slot_a_; }
  int slot_b() const { return slot_b_; }
  double turn_remaining() const { return turn_rem_; }
  double cooldown_left() const { return cooldown_left_; }

  // 每帧调用（RM 接管中）。输出本帧应瞄准的槽位与额外开火延迟
  // （TURNING 期 = 剩余转动时间，用于把瞄准点预测到到达时刻）。
  Phase update(const Input& in, double dt, int* out_slot,
               double* out_fire_offset) {
    turn_rem_ = 0.0;
    *out_slot = slot_a_;
    *out_fire_offset = 0.0;
    if (slot_a_ < 0 || std::abs(in.omega) < kMinPlanningOmega ||
        in.sigma_omega > kMaxPlanningOmegaSigma) {
      reset();
      return phase_;
    }
    const int dir = in.omega > 0 ? 1 : -1;
    if (last_dir_ != 0 && last_dir_ != dir) {
      reset();  // ω 反向：状态作废，由调用方重新选板
      return phase_;
    }
    last_dir_ = dir;
    const hit_solver::Input hs = to_hs(in);
    // 切换冷却计时（防振荡；紧急切换不受限）。
    if (cooldown_left_ > 0.0) {
      cooldown_left_ = std::max(0.0, cooldown_left_ - std::max(dt, 0.0));
    }

    if (phase_ == Phase::ATTACK) {
      const int b_slot = next_slot(in, slot_a_);
      const SwitchPlan plan = plan_switch(in, hs, slot_a_, b_slot,
                                          in.gimbal_bearing_rad,
                                          in.gimbal_pitch_rad);
      // 紧急：A 的当前命中已不可行（越过窗口）→ 立即切换。
      const hit_solver::Result ra = hit_solver::solve_slot(hs, slot_a_, 0.0);
      const bool emergency = !ra.feasible;
      // 正常：最晚启动时刻即将到达（确认帧的提前量计入 τ*，保证确认完成
      //       时仍不晚于最晚可行启动），冷却期内不再次切换。
      const bool ready =
          plan.ok &&
          plan.start_delay <=
              kStartConfirmFrames * std::max(dt, 0.0) &&
          cooldown_left_ <= 0.0;
      if (ready) {
        ++start_confirm_;
      } else {
        start_confirm_ = 0;
      }
      if (plan.ok && (emergency || start_confirm_ >= kStartConfirmFrames)) {
        phase_ = Phase::TURNING;
        slot_b_ = b_slot;
        turn_rem_ = plan.t_turn;
        start_confirm_ = 0;
        cooldown_left_ = kSwitchCooldown;
        *out_slot = slot_b_;
        *out_fire_offset = plan.t_turn;
      }
      return phase_;
    }

    // TURNING：每帧重算剩余转动时间与 B 的预测位置（不追逐启动时刻旧值）。
    const TurnPlan tp = turn_plan(in, hs, slot_b_, in.gimbal_bearing_rad,
                                  in.gimbal_pitch_rad, 0.0);
    turn_rem_ = tp.ok ? tp.t_turn : 0.0;
    *out_slot = slot_b_;
    *out_fire_offset = turn_rem_;
    // 到达判定：反馈已对准 B 的命中点（与开火对准门同量级、更严）。
    if (tp.ok &&
        std::abs(wrap_pi(tp.yaw_target - in.gimbal_bearing_rad)) <=
            kArrivalAlignTol &&
        std::abs(tp.pitch_target - in.gimbal_pitch_rad) <=
            kArrivalPitchTol) {
      slot_a_ = slot_b_;
      slot_b_ = -1;
      phase_ = Phase::ATTACK;
      turn_rem_ = 0.0;
      *out_slot = slot_a_;
      *out_fire_offset = 0.0;
    }
    return phase_;
  }

 private:
  Phase phase_ = Phase::IDLE;
  int slot_a_ = -1;
  int slot_b_ = -1;
  int last_dir_ = 0;
  double turn_rem_ = 0.0;
  int start_confirm_ = 0;      // 启动切换的连续确认帧数
  double cooldown_left_ = 0.0; // s，切换冷却剩余
};

}  // namespace plate_value
}  // namespace training
