#pragma once
// 旋转靶选板：候选板滚动时域决策（基于统一整车相位模型，纯逻辑，无 ROS）。
//
// 每帧在有限预测窗口 W 内枚举策略并比较预期伤害，只执行当前最优策略的
// 第一步（滚动时域优化）：
//   S_stay     ：继续攻击锁定板 A（射击周期内可行即射，价值 = Σ P_hit）；
//   S_switch(j,τ)：继续攻击 A 至 τ，再转向板 j（转动期间板继续旋转，
//                 转向时间与到达后弹道解耦合迭代），随后攻击 j 至窗口末，
//                 价值扣切换成本 kSwitchCost；
//   S_wait(τ_w)：暂时等待 τ_w（停火但云台按 A 弹道解追踪），随后攻击 A
//                 至窗口末——停火不占射击周期，把后续 10 Hz 发射网格重新
//                 对齐到 A 的有利相位。
// 价值 = 窗口内 Σ P_hit（预期伤害）/窗口时长；P_hit 用真实预测四边形
// 估计：板面射线求交 + 角点四边形命中区域 + 入射角软截断 × 板面内命中
// 概率（命中点误差 = 模型不确定度 aim_sigma ⊕ 云台误差）。不以投影面积/
// 面积差/固定面积阈值作为选板依据。
//
// 时间链（各项只出现一次）：t_fire = latency + τ + T_g + t_launch，
// t_hit = t_fire + t_flight（solve_slot 的 fire_offset = τ + T_g +
// t_launch）。T_g 由云台梯形/三角速度剖面迭代。
//
// 切换稳定性：候选策略收益需超过继续攻击 kSwitchValueMargin 且连续
// kSwitchConfirmFrames 帧确认（价值滞回）；开始转向后必须完成该次切换
// （TURNING 期目标槽位锁定，瞬时角度不得重新夺回）；完成后进入
// kSwitchCooldown 冷却。等待策略同确认机制（WAITING 期锁定停火时长）。
// 物理板身份 = 槽位（随物理板绑定，换板不换身份）。A 当前不可行时不再
// 无条件转下一块板：滚动价值里"继续攻击"已含等待 A 重新可命中的射击
// （不可行帧 P_hit=0），紧急切换只在转向下一块板的价值确实更高时发生
// （A 即将转回正对时不得放弃 A）。
//
#include "hit_solver.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_value {

// ---- 决策参数（集中配置）----
constexpr double kGimbalMaxYawRate = 2.5;     // rad/s，云台最大角速度（仿真实际值，
                                              // 合成四元数沿最短弧匀速逼近）
constexpr int kTurnIterations = 12;           // 转动时间迭代上限
constexpr double kTurnConvergeEps = 1e-3;     // s，转动时间收敛门
constexpr double kArrivalAlignTol = 0.05;     // rad，到达判定（反馈与目标方位差）
constexpr double kArrivalPitchTol = 0.03;     // rad，到达判定（俯仰差）
constexpr double kMinPlanningOmega = 0.8;     // rad/s，|ω| 下限（选择器 CA 门同源）
constexpr double kMaxPlanningOmegaSigma = 0.15;  // rad/s，σ_ω 超过不规划（RM 不可信）
// ---- 滚动时域决策 ----
constexpr double kWindowS = 1.2;              // s，预测窗口
constexpr double kFireInterval = 0.10;        // s，射击周期（与 rotating_fire 同）
constexpr double kSwitchTauMax = 0.6;         // s，切换启动等待 τ 搜索上界
constexpr double kSwitchTauStep = 0.10;       // s，τ 网格步长
constexpr double kSwitchValueMargin = 0.10;   // 预期伤害份额，切换收益滞回
constexpr double kSwitchCost = 0.06;          // 预期伤害份额，切换成本（转动风险/身份
                                              // 转移，价值函数中扣除；待仿真标定）
constexpr int kSwitchConfirmFrames = 3;       // 连续确认帧数
constexpr double kSwitchCooldown = 0.30;      // s，切换冷却（防振荡）
// 切换启动提前量：τ* 落在"一个 τ 网格步长 + 两帧"内即启动（不叠加单独
// 启动确认）。注意旧口径 3 帧 = 0.0999 s < τ 网格步长 0.10 s，τ*=0.1 的
// 计划永远不"到期"，切换被量化卡 3 帧——这正是换板等待过长的原因之一。
constexpr double kMaxImpactAngle = 1.047;     // rad = 60°，与 hit_solver 同门

struct Input {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d muzzle = Eigen::Vector3d::Zero();
  double theta_now = 0.0;   // 统一车辆相位（图像时刻）
  double omega = 0.0;       // rad/s
  double alpha = 0.0;       // rad/s²
  double radius = 0.21;     // m
  int plate_count = 4;
  // 每块物理板的高度偏移（m，相对圆拟合中心 z；与 hit_solver 同口径，
  // 位置预测/弹道交点/命中区域共用同一套三维几何）。
  double plate_z_offset[8] = {};
  // 每块物理板的安装几何（车体坐标系角点；has=false 用默认矩形先验）。
  PlateGeometrySet geom;
  double sigma_center = 0.0;
  double sigma_radius = 0.0;
  double sigma_theta = 0.0;
  double sigma_omega = 0.0;
  double bullet_speed = 0.0;
  double latency = 0.0;     // s = 图像年龄 + 管道延迟（与 hit_solver::Input.latency 同口径）
  double fire_launch_delay = 0.0;  // s，发弹延迟（标定常数，时间链只计一次）
  double gimbal_bearing_rad = 0.0;  // 云台当前指向（世界系方位，枪线方向）
  double gimbal_pitch_rad = 0.0;    // 云台当前仰角（世界口径，solve_slot.pitch_angle 同）
};

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

// plate_value::Input → hit_solver::Input（字段同口径，含安装几何）。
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
  for (int s = 0; s < 8; ++s) hs.plate_z_offset[s] = in.plate_z_offset[s];
  hs.geom = in.geom;
  return hs;
}

// ---- 车辆相位 / 板几何（与 hit_solver 同一时间口径：lead 从图像时刻起算）----

inline double phase_at(const Input& in, double lead) {
  return in.theta_now + in.omega * lead + 0.5 * in.alpha * lead * lead;
}

inline double plate_angle(const Input& in, int slot, double lead) {
  return phase_at(in, lead) + slot * 2.0 * kPi / in.plate_count;
}

inline Eigen::Vector3d plate_position(const Input& in, int slot, double lead) {
  return hit_solver::plate_pose(to_hs(in), lead, slot).position;
}

// 枪（云台原点）→ 车心的方位。
inline double gun_bearing(const Input& in) {
  return std::atan2(-in.center.y(), -in.center.x());
}

// 下一块朝向枪口的板（槽位推导）：slot_B = (slot_A − sign(ω)) mod N。
inline int next_slot(const Input& in, int slot_a) {
  const int n = in.plate_count > 0 ? in.plate_count : 4;
  const int dir = in.omega > 0 ? 1 : -1;
  return ((slot_a - dir) % n + n) % n;
}

// ---- 云台运动模型（与仿真实现一致：命令目标角以最大角速度沿最短弧
//      匀速逼近，四元数 slerp 限速，无加速度段/惯性）----

// 单轴最短转动时间（匀速限速模型）。
inline double axis_turn_time(double delta, double v_max) {
  delta = std::abs(delta);
  if (!(delta > 0.0)) return 0.0;
  if (!(v_max > 0.0)) return 1e9;
  return delta / v_max;
}

// 双轴（yaw + pitch）同时转动：仿真沿合成四元数最短弧以 2.5 rad/s 匀速
// 逼近，总转动角 ≈ hypot(Δyaw, Δpitch)；yaw 走最短圆周路径。换板提前量
// 由此按云台实际转向速度计算（不再用比仿真慢的梯形/加速度模型——旧
// 模型高估转动时间，导致切换启动偏晚、到达时错过下一板峰值）。
inline double gimbal_turn_time(double yaw0, double pitch0, double yaw1,
                               double pitch1) {
  return std::hypot(wrap_pi(yaw1 - yaw0), pitch1 - pitch0) /
         kGimbalMaxYawRate;
}

// ---- 云台转动时间迭代 ----

struct TurnPlan {
  bool ok = false;           // 迭代收敛
  double t_turn = 0.0;       // s，从启动角到目标的转动时间
  double yaw_target = 0.0;   // rad，到达后瞄准方位（世界系 bearing）
  double pitch_target = 0.0; // rad，到达后仰角（solve_slot.pitch_angle 口径）
  double lead_hit = 0.0;     // 到达后立即开火的命中时刻（lead 口径，
                             // 即 t_hit = τ + T_g + latency + t_flight）
};

// 从 (start_yaw, start_pitch) 出发、以 fire_offset 为额外开火延迟（= 启动
// 等待 τ），转向 slot 板的最短时间。板在转动期间继续旋转：目标角按
// "到达后立即开火"的弹道命中点计算（solve_slot(fire_offset + T_g)），
// 与转动时间相互耦合，迭代至收敛。
inline TurnPlan turn_plan(const Input& in, const hit_solver::Input& hs,
                          int slot, double start_yaw, double start_pitch,
                          double fire_offset) {
  TurnPlan tp;
  // 初值：当前时刻板方位差 / 最大 yaw 速度。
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
  tp.lead_hit = r.lead_time;  // t_hit = τ + T_g + latency + t_flight
  return tp;
}

// ---- 期望命中概率（真实预测四边形，非投影面积/固定阈值）----

// 云台对准误差的期望 1σ（rad，视线方向）：不是对准门的最大值，而是
// 前馈跟踪下到达/跟踪期的典型剩余误差（待实机按弹着点标定）。
constexpr double kGimbalErrSigma = 0.02;  // rad

// P_hit = 板面四边形内命中概率 × 入射角软截断。命中点误差
// σ = √(σ_aim² + (d·tan(σ_gimbal))²)：σ_aim 为命中点模型不确定度
// （hit_solver 传播），σ_gimbal 为云台对准误差（实测误差与期望 1σ 取
// 大者，代表射击方向剩余误差）。板面内接半宽沿四边形两条边方向由真实
// 预测角点给出——上窄下宽/倾斜几何直接影响命中概率，不用固定矩形。
inline double p_hit(const hit_solver::Input& hs, int slot,
                    const hit_solver::Result& r, double gimbal_err_rad) {
  if (!r.ok || !r.feasible) return 0.0;
  const hit_solver::PlatePose pose = hit_solver::plate_pose(hs, r.lead_time, slot);
  const double half_a = 0.5 * (pose.corners[1] - pose.corners[0]).norm();
  const double half_b = 0.5 * (pose.corners[3] - pose.corners[0]).norm();
  const double d = std::max(r.horizon_distance, 1e-3);
  const double s_gim =
      std::tan(std::max(gimbal_err_rad, kGimbalErrSigma)) * d;
  const double s = std::hypot(r.aim_sigma, s_gim);
  if (!(s > 1e-9)) return 1.0;
  const double p_a = std::erf(half_a / (std::sqrt(2.0) * s));
  const double p_b = std::erf(half_b / (std::sqrt(2.0) * s));
  const double im = r.impact_angle_rad;
  if (!(im < kMaxImpactAngle)) return 0.0;
  const double f_impact =
      std::pow(std::cos(kPi * im / (2.0 * kMaxImpactAngle)), 2);
  return std::clamp(p_a * p_b * f_impact, 0.0, 1.0);
}

// ---- 策略价值（窗口内预期伤害 = Σ P_hit）----

// 攻击板 slot：从 t0 到 t_end 按射击周期枚举开火机会（每发 fire_offset =
// 开火时刻 + 发弹延迟），价值 = Σ P_hit。feasible 由 solve_slot 的
// 真实四边形/射线求交/入射角给出；不可行帧不计价值（等下一发窗口）。
inline double attack_value(const hit_solver::Input& hs, const Input& in,
                           int slot, double t0, double t_end,
                           double gimbal_err_rad) {
  double v = 0.0;
  for (double t = t0; t <= t_end + 1e-9; t += kFireInterval) {
    const hit_solver::Result r =
        hit_solver::solve_slot(hs, slot, t + in.fire_launch_delay);
    v += p_hit(hs, slot, r, gimbal_err_rad);
  }
  return v;
}

// 等待 τ_w 后攻击板 slot_a（暂时等待：不转向，等待期停火、云台按 A 的
// 弹道解追踪）。停火期间不占 10 Hz 射击周期，等待结束后立刻恢复发射——
// 把发射网格重新对齐到 A 的有利相位（攻击价值即从 τ_w 起的网格 Σ P_hit）。
// 切换目标板必须保留车体状态/安装几何：本函数不触碰任何几何参数。
inline double wait_value(const hit_solver::Input& hs, const Input& in,
                         int slot_a, double tau_w, double gimbal_err_rad) {
  return attack_value(hs, in, slot_a, tau_w, kWindowS, gimbal_err_rad);
}

// 等待 τ 后转向板 j 的总价值：等待期攻击 A（[0, τ]，云台按 A 的弹道解
// 追踪）+ 转动 + 攻击 j（[τ+T_g, W]），扣切换成本 kSwitchCost。返回 <0
// 表示该候选不可行（转动时间迭代未收敛等）。
inline double switch_value(const Input& in, const hit_solver::Input& hs,
                           int slot_a, int slot_j, double tau,
                           double gimbal_err_rad) {
  double y0 = in.gimbal_bearing_rad;
  double p0 = in.gimbal_pitch_rad;
  const hit_solver::Result ra =
      hit_solver::solve_slot(hs, slot_a, tau + in.fire_launch_delay);
  if (ra.ok) {
    y0 = std::atan2(ra.aim_point.y(), ra.aim_point.x());
    p0 = ra.pitch_angle;
  }
  const TurnPlan tp =
      turn_plan(in, hs, slot_j, y0, p0, tau + in.fire_launch_delay);
  if (!tp.ok) return -1.0;
  double v = attack_value(hs, in, slot_a, 0.0, tau, gimbal_err_rad);
  v += attack_value(hs, in, slot_j, tau + tp.t_turn, kWindowS, gimbal_err_rad);
  return v - kSwitchCost;
}

// ---- 预测换板状态机（滚动时域决策 + 切换滞回 + 身份锁定）----

class SwitchController {
 public:
  enum class Phase {
    IDLE,     // 未锁定 / RM 不可信：交回调用方重新选板
    ATTACK,   // 攻击 A；每帧滚动重算最优策略（继续攻击/切换/等待）
    TURNING,  // 已锁定 B：云台连续转向 B 的预测位置（不可被瞬时角度夺回）
    WAITING,  // 计划内停火等待：云台继续按 A 弹道解追踪，锁定停火时长
  };

  void reset() {
    phase_ = Phase::IDLE;
    slot_a_ = -1;
    slot_b_ = -1;
    last_dir_ = 0;
    turn_rem_ = 0.0;
    wait_rem_ = 0.0;
    switch_confirm_ = 0;
    switch_candidate_ = -1;
    wait_confirm_ = 0;
    cooldown_left_ = 0.0;
    last_plan_delay_ = 0.0;
    last_value_margin_ = 0.0;
    planned_next_slot_ = -1;
  }
  void set_locked(int slot) {
    if (slot < 0) return;
    slot_a_ = slot;
    slot_b_ = -1;
    phase_ = Phase::ATTACK;
    turn_rem_ = 0.0;
    wait_rem_ = 0.0;
    switch_confirm_ = 0;
    switch_candidate_ = -1;
    wait_confirm_ = 0;
    cooldown_left_ = 0.0;
  }
  bool locked() const { return slot_a_ >= 0 && phase_ != Phase::IDLE; }
  Phase phase() const { return phase_; }
  int slot_a() const { return slot_a_; }
  int slot_b() const { return slot_b_; }
  double turn_remaining() const { return turn_rem_; }
  double wait_remaining() const { return wait_rem_; }
  double cooldown_left() const { return cooldown_left_; }
  double last_plan_delay() const { return last_plan_delay_; }  // 最近计划 τ*（诊断）
  double last_value_margin() const { return last_value_margin_; }  // 切换收益（诊断）
  // 提前规划下一块板：最近一次滚动决策给出的下一目标板槽位（-1 = 暂无）。
  // 规划在攻击 A 期间每帧维护，云台在 τ* 到期时开始转向准备。
  int planned_next_slot() const { return planned_next_slot_; }
  // 切换启动次数（诊断：换板频率/卡顿的直接证据）。
  int switch_count() const { return switch_count_; }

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
    // 云台误差代理：当前对 A 命中时刻瞄准点的跟踪误差（p_hit 内与期望
    // 1σ kGimbalErrSigma 取大者）。
    double gimbal_err = kGimbalErrSigma;
    {
      const hit_solver::Result r_now =
          hit_solver::solve_slot(hs, slot_a_, in.fire_launch_delay);
      if (r_now.ok) {
        gimbal_err = std::max(
            gimbal_err,
            std::hypot(
                wrap_pi(std::atan2(r_now.aim_point.y(), r_now.aim_point.x()) -
                        in.gimbal_bearing_rad),
                r_now.pitch_angle - in.gimbal_pitch_rad));
      }
    }

    if (phase_ == Phase::ATTACK) {
      // ---- 滚动时域决策：同时评估继续攻击 A、切换到各板（启动延迟 τ）、
      //      暂时等待（停火 τ_w）三种动作，只执行当前最优动作的第一步 ----
      const double v_stay = attack_value(hs, in, slot_a_, 0.0, kWindowS,
                                         gimbal_err);
      double best_v = v_stay;
      int best_j = -1;
      double best_tau = 0.0;
      for (int j = 0; j < in.plate_count; ++j) {
        if (j == slot_a_) continue;
        for (double tau = 0.0; tau <= kSwitchTauMax + 1e-9;
             tau += kSwitchTauStep) {
          const double v = switch_value(in, hs, slot_a_, j, tau, gimbal_err);
          if (v > best_v + 1e-9) {
            best_v = v;
            best_j = j;
            best_tau = tau;
          }
        }
      }
      // 等待候选（τ_w > 0 才有意义；τ_w = 0 与 stay 等价）。停火期间
      // 不占 10 Hz 射击周期，等待把发射网格对齐到 A 的有利相位。
      double best_wait_v = -1.0;
      double best_wait_tau = 0.0;
      for (double tau_w = kSwitchTauStep; tau_w <= kSwitchTauMax + 1e-9;
           tau_w += kSwitchTauStep) {
        const double v = wait_value(hs, in, slot_a_, tau_w, gimbal_err);
        if (v > best_wait_v) {
          best_wait_v = v;
          best_wait_tau = tau_w;
        }
      }
      last_value_margin_ = std::max(best_v, best_wait_v) - v_stay;
      last_plan_delay_ = best_j >= 0 ? best_tau : 0.0;
      // 提前规划下一块板：攻击 A 期间每帧维护最优下一板与其启动延迟，
      // τ* 到期时云台开始转向准备（见启动条件）。
      planned_next_slot_ = best_j;
      // 紧急：A 的当前命中已不可行。不再无条件转下一块板——继续攻击的
      // 价值已含等待 A 重新可命中的射击（不可行帧 P_hit=0），紧急切换
      // 只在"立即转向某候选板"的价值确实更高时免确认启动；候选评估
      // **全部其他板**（τ=0）取价值最大者，而不是只转旋转方向上的
      // next_slot（next_slot 可能已转出，盲转会浪费一次转动）。A 即将
      // 转回正对时继续按 stay/wait 计划执行，不得放弃 A。
      const hit_solver::Result ra =
          hit_solver::solve_slot(hs, slot_a_, in.fire_launch_delay);
      bool emergency = false;
      int em_slot = next_slot(in, slot_a_);
      if (!ra.feasible) {
        double em_v = -1e9;
        for (int j = 0; j < in.plate_count; ++j) {
          if (j == slot_a_) continue;
          const double v =
              switch_value(in, hs, slot_a_, j, 0.0, gimbal_err);
          if (v > em_v) {
            em_v = v;
            em_slot = j;
          }
        }
        emergency = em_v > v_stay + kSwitchValueMargin;
        if (emergency) planned_next_slot_ = em_slot;  // 诊断与执行一致
      }
      // 切换候选确认：价值滞回 + 连续确认（防边界带反复抢占）。
      if (best_j >= 0 && best_v - v_stay > kSwitchValueMargin) {
        if (switch_candidate_ == best_j) {
          ++switch_confirm_;
        } else {
          switch_candidate_ = best_j;
          switch_confirm_ = 1;
        }
      } else {
        switch_candidate_ = -1;
        switch_confirm_ = 0;
      }
      // 等待候选确认（同滞回/确认机制；与切换候选并存时切换优先）。
      if (best_wait_v > v_stay + kSwitchValueMargin) {
        ++wait_confirm_;
      } else {
        wait_confirm_ = 0;
      }
      // 启动条件：τ* 落在确认帧提前量内（确认完成时仍不晚于最优启动），
      // 冷却期内不再次切换。3 帧价值优势确认已保证稳定性，到期即启动，
      // 不再叠加 3 帧启动确认——旧链路（确认 3 + 启动 3 ≈ 0.2 s）造成
      // 换板等待过长、到达时错过下一板峰值。
      const bool ready =
          switch_confirm_ >= kSwitchConfirmFrames &&
          best_tau <=
              std::max(kSwitchTauStep, 2.0 * std::max(dt, 0.0)) + 1e-9 &&
          cooldown_left_ <= 0.0;
      if (emergency || ready) {
        const int j = emergency ? em_slot : best_j;
        // 以当前时刻重算转向计划（τ=0），转动期间板继续旋转。
        const TurnPlan tp =
            turn_plan(in, hs, j, in.gimbal_bearing_rad, in.gimbal_pitch_rad,
                      in.fire_launch_delay);
        if (tp.ok) {
          phase_ = Phase::TURNING;
          slot_b_ = j;
          turn_rem_ = tp.t_turn;
          ++switch_count_;
          switch_confirm_ = 0;
          switch_candidate_ = -1;
          wait_confirm_ = 0;
          cooldown_left_ = kSwitchCooldown;
          *out_slot = slot_b_;
          *out_fire_offset = turn_rem_;
        }
      } else if (wait_confirm_ >= kSwitchConfirmFrames &&
                 cooldown_left_ <= 0.0) {
        // 暂时等待：锁定停火时长（计划第一步），云台继续按 A 弹道解追踪。
        phase_ = Phase::WAITING;
        wait_rem_ = best_wait_tau;
        wait_confirm_ = 0;
        *out_slot = slot_a_;
        *out_fire_offset = 0.0;
      }
      return phase_;
    }

    if (phase_ == Phase::WAITING) {
      // 计划内停火等待：目标槽位不变（物理板身份锁定），云台继续追踪 A。
      wait_rem_ = std::max(0.0, wait_rem_ - std::max(dt, 0.0));
      *out_slot = slot_a_;
      *out_fire_offset = 0.0;
      const hit_solver::Result ra =
          hit_solver::solve_slot(hs, slot_a_, in.fire_launch_delay);
      // 等待期间 A 不可行（或等待结束）：交回 ATTACK 滚动决策，由价值
      // 比较决定紧急切换还是继续按 stay/wait 计划执行。
      if (!ra.feasible || wait_rem_ <= 0.0) {
        phase_ = Phase::ATTACK;
        wait_confirm_ = 0;
      }
      return phase_;
    }

    // TURNING：每帧重算剩余转动时间与 B 的预测位置（不追逐启动时刻旧值），
    // 目标槽位锁定——瞬时角度变化不得重新夺回，必须完成本次切换。
    const TurnPlan tp =
        turn_plan(in, hs, slot_b_, in.gimbal_bearing_rad, in.gimbal_pitch_rad,
                  in.fire_launch_delay);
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
  double wait_rem_ = 0.0;         // s，等待剩余（WAITING 期锁定）
  int switch_confirm_ = 0;        // 候选板价值优势连续确认帧数
  int switch_candidate_ = -1;     // 待确认的更优板
  int wait_confirm_ = 0;          // 等待策略价值优势连续确认帧数
  int switch_count_ = 0;          // 切换启动次数（诊断）
  double cooldown_left_ = 0.0;    // s，切换冷却剩余
  double last_plan_delay_ = 0.0;      // 最近一次计划启动延迟（诊断）
  double last_value_margin_ = 0.0;    // 最近一次最优动作收益（诊断）
  int planned_next_slot_ = -1;        // 最近一次计划的下一板槽位（诊断）
};

}  // namespace plate_value
}  // namespace training
