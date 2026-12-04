#pragma once
// 旋转靶射击决策模块（纯逻辑，无 ROS 依赖）。静止/平移路径不经过本模块；
// 普通目标保持 lesson05 原有 CA 射击逻辑，两者只在 IO 层汇合开火输出。
//
// 职责：
//   1. 统一旋转目标的时间口径：实际发射时刻 t_fire = latency + fire_offset
//      （fire_offset = 到达约束顺延量），弹丸命中时刻 t_hit = t_fire +
//      t_flight（solve_slot 的 lead_time），相位预测到 t_hit。
//   2. 选板 = plate_value::AreaSelector：统一预测时刻（命中时刻）比较
//      全部可见且可命中板的真实投影面积（整车安装几何四角点 + Shoelace），
//      选面积最大者，带切换滞回。选板、目标预测、弹道解算、云台控制与
//      开火输出始终使用同一物理板身份（slot，经 solve_slot(slot, delay)
//      一条链给出瞄准点/俯仰/飞行时间/可行性/不确定度）。
//   3. 独立开火状态机：AIMING（瞄准）/ READY（待发）/ FIRING（持续射击）/
//      TRACKING（追踪，射击冷却周期内）。进入/保持双阈值滞回，短暂预测
//      波动不引起状态反复跳变。换板即换目标板：云台沿 2.5 rad/s 限速
//      转向新命中点期间由对准门/残余角速度门自然停火，无计划内停火状态。
//   4. 按真实射击冷却周期（kFireInterval=10 Hz）持续发射；仅在弹道不可行、
//      目标身份失效、云台未到位（含残余角速度）或预测确实不可信时停火。
//   5. 旋转专属命中条件：相位预测误差（σ_θ/σ_ω → aim_sigma）、预测时间
//      误差（统一 t_fire/t_hit 口径）、云台残余角速度门（EMA 估计，进入/
//      保持双阈值）、弹道交点误差（eval_plate 全几何检查）。不靠放宽门控
//      换取发射数。
//   6. 云台命令 = 命中时刻瞄准角（无固定提前角/前馈）：以实际命中时刻
//      为统一预测时刻，综合云台当前角度、云台到达模型（匀速限速
//      2.5 rad/s，仿真实际响应）、发射调度延迟与弹丸飞行时间做到达
//      约束调度——云台按当前延迟到不了瞄准点就顺延发射时刻并重解弹道
//      （板位置随预测时刻重新计算），消除追尾式滞后。视线角速度保留
//      为诊断量级，用真实板面运动（安装几何链解析导数）而非整圆近似。
//   7. 弹道数学复用 hit_solver（solve_slot 固定槽位解 + eval_plate 全
//      几何检查）；选板复用 plate_value::AreaSelector（面积比较 + 滞回），
//      不复制分叉。
//
#include "hit_solver.hpp"
#include "plate_value.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <Eigen/Core>

namespace training {
namespace rotating_fire {

// ---- 旋转靶射击参数（集中配置）----
constexpr double kFireGimbalYawTol = 0.10;       // rad，对准进入门
constexpr double kFireGimbalPitchTol = 0.06;     // rad
constexpr double kFireKeepRatio = 1.5;           // 保持滞回系数（对准/σ/残余速率）
constexpr double kMaxFireAimSigma = 0.05;        // m，命中点预测不确定度门
constexpr double kMaxGimbalResidualRate = 0.8;   // rad/s，云台残余角速度进入门
constexpr int kGimbalSettleFrames = 3;           // 连续低速率帧数（判定云台已静止，
                                                 // 避免 EMA 长尾阻滞发射）
constexpr double kFireInterval = 0.10;           // s，真实射击冷却周期（10 Hz）
constexpr int kFireStableFrames = 3;             // 连续有效帧门
// ---- 云台到达模型（与仿真实现一致：命令目标角以最大角速度沿最短弧
//      匀速逼近，无惯性与滞后常数——不是固定提前角/前馈）----
constexpr double kGimbalSlewRate = 2.5;          // rad/s，仿真 vehicle.gimbal_rotation_speed
constexpr int kArrivalIterations = 4;            // 到达约束-弹道耦合迭代上限
constexpr double kArrivalTolS = 0.005;           // s，到达约束收敛门
constexpr double kMaxArrivalDelayS = 0.30;       // s，到达约束单次顺延上限（防无限
                                                 // 顺延：云台真赶不上时由开火门
                                                 // 兜底，不无限推迟命中时刻）
// 发弹延迟（开火指令 → 弹丸实际出膛，s）：时间链中唯一未实测项，标定
// 常数；t_fire = latency + fire_offset + kFireLaunchDelay、t_hit =
// t_fire + t_flight，瞄准点与命中预测按同一 t_hit 解算——四个时间项
// （相机时间戳/程序延迟/云台运动时间+发弹延迟/飞行时间）各出现一次，
// 不重复计入。仿真器发弹延迟待 [pred_err] 时间误差标定，默认 0。
constexpr double kFireLaunchDelay = 0.0;         // s

enum class FirePhase {
  AIMING,     // 瞄准：云台未对准真实瞄准点（或帧中断）
  READY,      // 待发：已对准但弹道/预测/残余角速度瞬时未过
  FIRING,     // 持续射击：全部条件满足，本帧发出开火
  TRACKING,   // 追踪：条件满足，处于射击冷却周期内（按 10 Hz 节奏）
};

enum class StopReason {
  NONE = 0,      // 无停机条件
  BALLISTIC = 1, // 弹道不可行
  IDENTITY = 2,  // 目标身份失效（未锁定/无法选板）
  GIMBAL = 3,    // 云台未到位（含残余角速度）
  PREDICTION = 4,// 预测不可信（rm_predict_ok 过期/σ 超限）
  UNSTABLE = 5,  // 帧间隔中断
};

struct Input {
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d muzzle = Eigen::Vector3d::Zero();
  double theta_now = 0.0;   // 统一车辆相位（图像时刻）
  double omega = 0.0;       // rad/s
  double alpha = 0.0;       // rad/s²
  double radius = 0.21;     // m
  int plate_count = 4;
  // 每块物理板的高度偏移（m，与 hit_solver 同口径）。
  double plate_z_offset[8] = {};
  // 每块物理板的安装几何（车体坐标系角点；has=false 用默认矩形先验）。
  PlateGeometrySet geom;
  double sigma_center = 0.0;
  double sigma_radius = 0.0;
  double sigma_theta = 0.0;
  double sigma_omega = 0.0;
  double bullet_speed = 0.0;
  double latency = 0.0;     // s = 图像年龄 + 管道延迟（图像时刻→命中）
  double remaining_gimbal_lead = 0.07;  // s = 当前时刻起尚未消耗的管道提前量
  bool rm_predict_ok = false;  // 旋转模型此刻可做有界预测
  double gimbal_bearing_rad = 0.0;  // 云台当前指向（世界系方位）
  double gimbal_pitch_rad = 0.0;    // 云台当前仰角（solve_slot.pitch_angle 口径）
  double dt = 0.0;                  // 帧间隔（连续性与冷却计时）
};

struct Output {
  bool engaged = false;        // 本帧由本模块接管（模型可信且已锁定）
  FirePhase phase = FirePhase::AIMING;
  StopReason stop_reason = StopReason::NONE;
  int slot = -1;               // 物理板身份（全链路唯一）
  double fire_offset = 0.0;    // 到达约束顺延量（s，含发弹延迟之前的部分）
  double t_fire = 0.0;         // 实际发射时刻（图像时刻口径：latency+fire_offset+
                               // 发弹延迟）
  double t_hit = 0.0;          // 弹丸命中时刻（= t_fire + t_flight）
  double locked_area = 0.0;    // 锁定板投影面积（诊断，m²）
  double area_rho = 1.0;       // ρ = 锁定板/最大候选面积（诊断）
  int switch_count = 0;        // 面积切换次数（诊断）
  hit_solver::Result solve;    // 弹道解（aim_point/pitch/t_flight/feasible/aim_sigma）
  // 视线角速度（rad/s，命中时刻瞄准线的解析角速度，诊断量级）与云台
  // 命令角（世界口径：cmd = 命中时刻瞄准角，无固定前馈；发射调度延迟
  // 已含到达约束）。开火对准门仍对 solve 的真实命中时刻瞄准点校验
  // （最终瞄准与开火同一板、同一命中时刻）。
  double los_yaw_rate = 0.0;
  double los_pitch_rate = 0.0;
  double cmd_yaw = 0.0;
  double cmd_pitch = 0.0;
  bool shoot = false;
};

class Controller {
 public:
  void reset() {
    selector_.reset();
    phase_ = FirePhase::AIMING;
    was_firing_ = false;
    stable_ = 0;
    time_ = 0.0;
    last_shot_t_ = -1e9;
    rate_yaw_ = 0.0;
    rate_pitch_ = 0.0;
    raw_rate_ = 0.0;
    settled_ = 0;
    has_prev_gimbal_ = false;
    last_chosen_slot_ = -1;
    last_chosen_area_ = 0.0;
  }
  // 是否已持有物理板身份（供调用方决定是否允许选板解介入）。
  bool locked() const { return selector_.locked(); }

  Output update(const Input& in) {
    Output out;
    time_ += std::max(in.dt, 0.0);
    // 连续有效帧（帧间隔中断 → 停火，与 lesson05 同语义）。
    const bool continuous = in.dt > 0.0 && in.dt < 0.2;
    stable_ = continuous ? stable_ + 1 : 0;
    // 云台残余角速度估计（反馈差分 + EMA，低增益抑制差分噪声——真实
    // 转场瞬态持续 0.2 s 以上仍能被捕获）。连续 kGimbalSettleFrames 帧
    // 实测低速率时判定云台已静止，以实测为准（EMA 长尾不再阻滞发射）。
    if (has_prev_gimbal_ && in.dt > 1e-6) {
      const double ry =
          std::abs(plate_value::wrap_pi(in.gimbal_bearing_rad - prev_yaw_)) /
          in.dt;
      const double rp = std::abs(in.gimbal_pitch_rad - prev_pitch_) / in.dt;
      rate_yaw_ = rate_yaw_ * 0.85 + ry * 0.15;
      rate_pitch_ = rate_pitch_ * 0.85 + rp * 0.15;
      raw_rate_ = std::max(ry, rp);
      settled_ = (raw_rate_ <= kMaxGimbalResidualRate) ? settled_ + 1 : 0;
    } else {
      settled_ = 0;
    }
    prev_yaw_ = in.gimbal_bearing_rad;
    prev_pitch_ = in.gimbal_pitch_rad;
    has_prev_gimbal_ = true;

    // ---- 1) 预测可信门：旋转模型失效 → 不接管（调用方回退 CA）----
    if (!in.rm_predict_ok) {
      selector_.reset();
      phase_ = FirePhase::AIMING;
      was_firing_ = false;
      out.stop_reason = StopReason::PREDICTION;
      return out;
    }

    // ---- 2) 面积选板（plate_value::AreaSelector）：统一预测时刻比较
    //      全部可见且可命中板的真实投影面积。----
    hit_solver::Input hs;
    hs.muzzle = in.muzzle;
    hs.center = in.center;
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
    // 初始锁定：用最正对板的一次性弹道解取得统一预测时刻，再按面积选板。
    if (!selector_.locked()) {
      const hit_solver::Result acquire = hit_solver::solve(hs, nullptr);
      if (!acquire.ok) {
        phase_ = FirePhase::AIMING;
        was_firing_ = false;
        out.stop_reason = StopReason::IDENTITY;
        return out;
      }
      double area = 0.0;
      selector_.update(hs, acquire.lead_time, in.muzzle, &area);
      last_chosen_slot_ = selector_.slot();
      last_chosen_area_ = area;
    }
    if (selector_.slot() < 0) {
      phase_ = FirePhase::AIMING;
      was_firing_ = false;
      out.stop_reason = StopReason::IDENTITY;
      return out;
    }

    // ---- 3) 弹道解（锁定板，统一预测时刻）+ 面积选板 + 到达约束调度 ----
    double launch_delay = kFireLaunchDelay;
    out.solve = hit_solver::solve_slot(hs, selector_.slot(), launch_delay);
    int target_slot = selector_.slot();
    double locked_area = 0.0;
    if (out.solve.ok) {
      // 统一预测时刻选板：在锁定板命中时刻比较全部板真实投影面积。
      target_slot = selector_.update(hs, out.solve.lead_time, in.muzzle,
                                     &locked_area);
      if (target_slot != last_chosen_slot_ && last_chosen_slot_ >= 0) {
        std::cout << "[switch] area " << last_chosen_slot_ << "->"
                  << target_slot << " A=" << last_chosen_area_ << "->"
                  << locked_area << " rho=" << selector_.rho()
                  << " count=" << selector_.switch_count() << "\n";
      }
      last_chosen_slot_ = target_slot;
      last_chosen_area_ = locked_area;
      if (target_slot != selector_.slot() ||
          target_slot != (out.solve.ok ? out.solve.slot : -1)) {
        // 目标板改变：同一命中时刻口径重解该板（选板与弹道同一块板）。
        out.solve = hit_solver::solve_slot(hs, target_slot, launch_delay);
      }
      // 到达约束调度：云台从当前角度以 kGimbalSlewRate 沿最短弧转向
      // 命中时刻瞄准点（仿真实际响应模型：匀速限速跟随，无滞后常数）。
      // 若按当前命中时刻到不了，把发射调度延迟顺延到"到达即命中"的新
      // 命中时刻并重解弹道——预测时刻改变后板位置按同一几何链重新计算
      // （同一块板）。顺延量逐帧从当前云台误差重算（云台逼近时单调
      // 减小，不跨帧累积），并受 kMaxArrivalDelayS 上限约束。
      double arrival_extra = 0.0;
      for (int i = 0; i < kArrivalIterations; ++i) {
        const double ay =
            std::atan2(out.solve.aim_point.y(), out.solve.aim_point.x());
        const double t_rem =
            in.remaining_gimbal_lead + launch_delay + out.solve.t_flight;  // 当前时刻→命中
        const double t_slew =
            std::hypot(plate_value::wrap_pi(ay - in.gimbal_bearing_rad),
                       out.solve.pitch_angle - in.gimbal_pitch_rad) /
            kGimbalSlewRate;
        if (!(t_rem > 0.0) || t_slew <= t_rem + kArrivalTolS) break;
        const double extra =
            std::min(t_slew - t_rem, kMaxArrivalDelayS - arrival_extra);
        if (extra <= kArrivalTolS) break;
        launch_delay += extra;
        arrival_extra += extra;
        out.solve = hit_solver::solve_slot(hs, target_slot, launch_delay);
        if (!out.solve.ok) break;
      }
      // 顺延事件诊断：只在顺延出现/结束时各打一条，记录量级。
      if (arrival_extra > 1e-3 && !was_delaying_) {
        std::cout << "[arrive] slot=" << target_slot
                  << " delay=" << arrival_extra << "s\n";
      }
      if (arrival_extra <= 1e-3 && was_delaying_) {
        std::cout << "[arrive] slot=" << target_slot << " delay=0s\n";
      }
      was_delaying_ = arrival_extra > 1e-3;
    }
    out.engaged = true;
    out.slot = target_slot;
    out.locked_area = locked_area;
    out.area_rho = selector_.rho();
    out.switch_count = selector_.switch_count();
    out.fire_offset = launch_delay - kFireLaunchDelay;  // 到达约束顺延量
    out.t_fire = in.latency + launch_delay;  // 实际发射时刻
    out.t_hit = out.solve.ok ? out.solve.lead_time : 0.0;  // 命中时刻

    // ---- 4) 视线角速度（诊断）+ 开火状态机（进入/保持双阈值滞回）----
    const bool keep = was_firing_;
    double aim_yaw = 0.0;
    double aim_pitch = 0.0;
    if (out.solve.ok) {
      aim_yaw = std::atan2(out.solve.aim_point.y(), out.solve.aim_point.x());
      aim_pitch = out.solve.pitch_angle;
      // 命中时刻瞄准线的解析角速度（诊断量级）：用真实板面运动——整车
      // 安装几何链的解析导数（安装偏航/倾角/高度差/半径偏移都包含），
      // 不用整圆近似；与 aim_point 同一块板、同一命中时刻。
      const Eigen::Vector3d v_plate =
          hit_solver::plate_velocity(hs, out.solve.lead_time, target_slot);
      const Eigen::Vector3d& l = out.solve.aim_point;  // 枪口→命中点
      const double d2 = l.x() * l.x() + l.y() * l.y();
      if (d2 > 1e-9) {
        out.los_yaw_rate = (l.x() * v_plate.y() - l.y() * v_plate.x()) / d2;
        const double d = std::sqrt(d2);
        const double dd = (l.x() * v_plate.x() + l.y() * v_plate.y()) / d;
        const double zz = l.z() + 0.5 * hit_solver::kGravity *
                                       out.solve.t_flight * out.solve.t_flight;
        out.los_pitch_rate = -zz * dd / (d2 + zz * zz);
      }
      // 命令 = 命中时刻瞄准角（无固定提前角/前馈）。仿真云台是匀速限速
      // 跟随器（2.5 rad/s），稳态滞后 ≈ 0——固定前馈只会造成超前偏置；
      // 大误差的追尾滞后由上面的到达约束调度消除（发射时刻顺延到云台
      // 到达后，而不是让云台追一个永远赶不上的命中时刻）。
      out.cmd_yaw = aim_yaw;
      out.cmd_pitch = aim_pitch;
    }
    const double yaw_err =
        std::abs(plate_value::wrap_pi(aim_yaw - in.gimbal_bearing_rad));
    const double pitch_err = std::abs(aim_pitch - in.gimbal_pitch_rad);

    // 对准门按锁定板真实四角点计算：固定角度阈值对远距离小装甲板过宽，
    // 会在云台仍偏离板面时提前开火。取板四角相对板心瞄准角的内接半角，
    // 再留 30% 边缘余量；安装倾角/梯形/高度差均由同一套几何体现。
    double yaw_min = 1e9, yaw_max = -1e9;
    double pitch_min = 1e9, pitch_max = -1e9;
    if (out.solve.ok) {
      const hit_solver::PlatePose pose =
          hit_solver::plate_pose(hs, out.solve.lead_time, target_slot);
      for (const Eigen::Vector3d& corner : pose.corners) {
        const Eigen::Vector3d ray = corner - in.muzzle;
        const double corner_yaw = std::atan2(ray.y(), ray.x());
        const double corner_pitch =
            std::atan2(ray.z() + 0.5 * hit_solver::kGravity *
                                      out.solve.t_flight * out.solve.t_flight,
                       std::hypot(ray.x(), ray.y()));
        const double dy = plate_value::wrap_pi(corner_yaw - aim_yaw);
        const double dp = corner_pitch - aim_pitch;
        yaw_min = std::min(yaw_min, dy);
        yaw_max = std::max(yaw_max, dy);
        pitch_min = std::min(pitch_min, dp);
        pitch_max = std::max(pitch_max, dp);
      }
    }
    const double yaw_halfspan = std::max(0.0, std::min(-yaw_min, yaw_max));
    const double pitch_halfspan =
        std::max(0.0, std::min(-pitch_min, pitch_max));
    const double yaw_geometry_tol =
        std::clamp(0.70 * yaw_halfspan, 0.003, kFireGimbalYawTol);
    const double pitch_geometry_tol =
        std::clamp(0.70 * pitch_halfspan, 0.003, kFireGimbalPitchTol);
    const double yaw_tol =
        keep ? yaw_geometry_tol * kFireKeepRatio : yaw_geometry_tol;
    const double pitch_tol =
        keep ? pitch_geometry_tol * kFireKeepRatio : pitch_geometry_tol;
    const double sigma_tol =
        keep ? kMaxFireAimSigma * kFireKeepRatio : kMaxFireAimSigma;
    const double rate_tol = keep ? kMaxGimbalResidualRate * kFireKeepRatio
                                 : kMaxGimbalResidualRate;
    const double max_rate = (settled_ >= kGimbalSettleFrames)
                                ? raw_rate_
                                : std::max(rate_yaw_, rate_pitch_);

    bool shoot = false;
    if (stable_ < kFireStableFrames) {
      phase_ = FirePhase::AIMING;
      out.stop_reason = StopReason::UNSTABLE;
    } else if (!out.solve.ok || !out.solve.feasible) {
      phase_ = FirePhase::READY;
      out.stop_reason = StopReason::BALLISTIC;
    } else if (yaw_err > yaw_tol || pitch_err > pitch_tol) {
      phase_ = FirePhase::AIMING;
      out.stop_reason = StopReason::GIMBAL;
    } else if (max_rate > rate_tol) {
      phase_ = FirePhase::READY;
      out.stop_reason = StopReason::GIMBAL;
    } else if (out.solve.aim_sigma > sigma_tol) {
      phase_ = FirePhase::READY;
      out.stop_reason = StopReason::PREDICTION;
    } else if (time_ - last_shot_t_ >= kFireInterval) {
      // 全部条件满足且到达射击冷却周期 → 发射。
      shoot = true;
      last_shot_t_ = time_;
      phase_ = FirePhase::FIRING;
      out.stop_reason = StopReason::NONE;
    } else {
      // 条件满足、处于冷却周期内 → 追踪（等下一发射击窗口）。
      phase_ = FirePhase::TRACKING;
      out.stop_reason = StopReason::NONE;
    }
    was_firing_ = shoot;
    out.shoot = shoot;
    out.phase = phase_;
    return out;
  }

 private:
  plate_value::AreaSelector selector_;
  FirePhase phase_ = FirePhase::AIMING;
  bool was_firing_ = false;
  int stable_ = 0;
  double time_ = 0.0;        // 累计时间（射击周期计时）
  double last_shot_t_ = -1e9;
  // 云台残余角速度（EMA + 静止判定）。
  double rate_yaw_ = 0.0;
  double rate_pitch_ = 0.0;
  double raw_rate_ = 0.0;
  int settled_ = 0;
  bool has_prev_gimbal_ = false;
  double prev_yaw_ = 0.0;
  double prev_pitch_ = 0.0;
  bool was_delaying_ = false;   // [arrive] 顺延事件诊断状态
  int last_chosen_slot_ = -1;   // [switch] area 事件日志状态
  double last_chosen_area_ = 0.0;
};

}  // namespace rotating_fire
}  // namespace training
