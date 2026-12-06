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
//      误差（统一 t_fire/t_hit 口径）、云台残余角速度门（相邻帧反馈差分
//      + 连续有效低速反馈确认到位，进入/保持双阈值；差分无效禁止放行）、
//      弹道交点误差（eval_plate 全几何检查）。不靠放宽门控换取发射数。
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
constexpr double kFireGimbalYawTol = 0.10;       // rad，对准进入门（暂保留固定容差口径；
                                                 // 矩形命中判定已实现为诊断量，待标定后再收紧）
constexpr double kFireGimbalPitchTol = 0.06;     // rad
constexpr double kFireKeepRatio = 1.5;           // 保持滞回系数（对准/σ/残余速率）
constexpr double kMaxFireAimSigma = 0.05;        // m，命中点预测不确定度门
constexpr double kMaxGimbalResidualRate = 0.8;   // rad/s，云台残余角速度进入门
constexpr int kGimbalSettleFrames = 2;           // 到位确认：连续"有效且低速"反馈差分
                                                 // 帧数（单帧低速不放行；比固定三帧
                                                 // 少等一帧；无效差分帧清零确认）
constexpr double kFireInterval = 0.10;           // s，真实射击冷却周期（10 Hz）
constexpr int kFireStableFrames = 3;             // 连续有效帧门（帧中断保护保留）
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
  // 车心速度（m/s，整车平移-旋转解耦）：选板/弹道/预测与 lesson04 预测框
  // 使用同一份中心平移预测（hit_solver::plate_pose 的 C(t+Δt)=C+V·Δt）。
  Eigen::Vector3d center_velocity = Eigen::Vector3d::Zero();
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
  double latency = 0.0;     // s = 图像年龄 + 管道延迟
  // 云台反馈角距当前时刻已过的时间（s，= 图像年龄）：反馈角是图像时刻
  // 的，到达判断必须先把反馈角按命令限速预测到当前时刻，时间基准才与
  // t_fire/t_hit 一致（否则漏算图像年龄段的云台运动）。
  double gimbal_feedback_age = 0.0;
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
  // 诊断：发射方向抛物线是否穿过最终预测时刻板矩形（命中判定门候选，
  // 待中心/相位误差标定后启用；当前门控仍用固定容差）。
  bool geom_hit = false;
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
    rate_valid_ = false;
    has_prev_gimbal_ = false;
    has_prev_cmd_ = false;
    prev_cmd_yaw_ = 0.0;
    prev_cmd_pitch_ = 0.0;
    last_chosen_slot_ = -1;
    last_chosen_area_ = 0.0;
  }
  // 是否已持有物理板身份（供调用方决定是否允许选板解介入）。
  bool locked() const { return selector_.locked(); }

  Output update(const Input& in) {
    Output out;
    time_ += std::max(in.dt, 0.0);
    // 连续有效帧（帧间隔中断 → 停火，与 lesson05 同语义）。中断上界
    // 0.5 s 对齐图像年龄门：0.2 s 会把低帧率下 llvmpipe 采集的正常节拍
    // 波动（实测 19 fps 下帧间隔波动到 0.45 s、目标仍持续有效）误判为
    // 中断，每次误判都重新经历三帧等待（E034 before 旋转日志：150 次
    // UNSTABLE 共 27.1 s）。
    const bool continuous = in.dt > 0.0 && in.dt < 0.5;
    stable_ = continuous ? stable_ + 1 : 0;
    // 云台残余角速度：相邻两帧反馈角差分（反馈角与图像时刻对齐，差分
    // 角跨本帧间隔，故除以 in.dt）。差分必须"可信"才参与开火判定：
    // 上一帧反馈存在、本帧反馈为有限值、dt∈(1e-6,0.2)。无效（首帧/
    // dt 异常/反馈缺失或非有限值）→ rate_valid_=false 且确认计数清零
    // ——不得把无效差分当成零角速度放行。rate_yaw_/rate_pitch_ EMA 保留
    // 作诊断，不参与开火门（长尾不能阻止已确认到位的云台开火）。
    const bool feedback_finite =
        std::isfinite(in.gimbal_bearing_rad) &&
        std::isfinite(in.gimbal_pitch_rad);
    if (has_prev_gimbal_ && feedback_finite && in.dt > 1e-6 && in.dt < 0.2) {
      const double ry =
          std::abs(plate_value::wrap_pi(in.gimbal_bearing_rad - prev_yaw_)) /
          in.dt;
      const double rp = std::abs(in.gimbal_pitch_rad - prev_pitch_) / in.dt;
      rate_yaw_ = rate_yaw_ * 0.85 + ry * 0.15;  // 诊断 EMA
      rate_pitch_ = rate_pitch_ * 0.85 + rp * 0.15;
      raw_rate_ = std::max(ry, rp);
      rate_valid_ = true;
      // 到位确认：连续 kGimbalSettleFrames 帧"有效且低速"的差分才算云台
      // 已静止。保持（was_firing_）期间按保持容差计，单帧略超进入门
      // 不打断确认；超容差或无效帧清零。
      const double settle_tol =
          was_firing_ ? kMaxGimbalResidualRate * kFireKeepRatio
                      : kMaxGimbalResidualRate;
      settled_ = (raw_rate_ <= settle_tol)
                     ? std::min(settled_ + 1, kGimbalSettleFrames)
                     : 0;
    } else {
      rate_valid_ = false;
      settled_ = 0;
    }
    if (feedback_finite) {
      prev_yaw_ = in.gimbal_bearing_rad;
      prev_pitch_ = in.gimbal_pitch_rad;
      has_prev_gimbal_ = true;
    } else {
      // 反馈缺失/非有限值：断开差分链，下一帧重新起对。
      has_prev_gimbal_ = false;
    }

    // 云台反馈角预测到当前时刻：反馈角是图像时刻的，图像年龄期间云台
    // 仍在按上一帧命令限速转动——沿上一帧命令方向按 kGimbalSlewRate
    // 外推（与仿真响应模型一致），不能把图像时刻反馈当成当前角度。
    const double feedback_age = std::clamp(in.gimbal_feedback_age, 0.0, 0.5);
    double gimbal_yaw_now = in.gimbal_bearing_rad;
    double gimbal_pitch_now = in.gimbal_pitch_rad;
    if (has_prev_cmd_) {
      const double max_step = kGimbalSlewRate * feedback_age;
      gimbal_yaw_now += std::clamp(
          plate_value::wrap_pi(prev_cmd_yaw_ - gimbal_yaw_now), -max_step,
          max_step);
      gimbal_pitch_now +=
          std::clamp(prev_cmd_pitch_ - gimbal_pitch_now, -max_step, max_step);
    }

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
    hs.center_velocity = in.center_velocity;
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

    // ---- 3) 弹道解 + 面积选板 + 到达约束调度。选板确认链/防抖是帧级
    //      状态（候选需连续多帧确认），每帧只在**最终命中时刻**推进一
    //      次；到达约束迭代只对锁定板求解（发射调度延迟只改变命中时刻，
    //      到不了才顺延），最终命中时刻再统一比较全部候选板——目标板
    //      改变必须重解弹道，不得沿用旧板解。----
    double launch_delay = kFireLaunchDelay;
    out.solve = hit_solver::solve_slot(hs, selector_.slot(), launch_delay);
    int target_slot = selector_.slot();
    double locked_area = 0.0;
    if (out.solve.ok) {
      double arrival_extra = 0.0;
      for (int i = 0; i < kArrivalIterations; ++i) {
        // 到达约束调度：云台从当前预测角度以 kGimbalSlewRate 沿最短弧
        // 转向锁定板命中时刻瞄准点。到不了就把发射调度延迟顺延到"到达
        // 即命中"的新命中时刻并重解弹道（板位置按同一几何链重新计算）。
        // 顺延量逐帧从当前云台误差重算（逼近时单调减小，不跨帧累积），
        // 受 kMaxArrivalDelayS 上限约束。
        const double ay =
            std::atan2(out.solve.aim_point.y(), out.solve.aim_point.x());
        // 时间基准统一到"当前时刻"：反馈角已预测到当前时刻，剩余时间 =
        // 管道延迟（latency − 反馈年龄）+ 发射调度 + 飞行时间。
        const double t_rem = (in.latency - feedback_age) + launch_delay +
                             out.solve.t_flight;
        const double t_slew =
            std::hypot(plate_value::wrap_pi(ay - gimbal_yaw_now),
                       out.solve.pitch_angle - gimbal_pitch_now) /
            kGimbalSlewRate;
        if (!(t_rem > 0.0) || t_slew <= t_rem + kArrivalTolS) break;
        const double extra =
            std::min(t_slew - t_rem, kMaxArrivalDelayS - arrival_extra);
        if (extra <= kArrivalTolS) break;
        launch_delay += extra;
        arrival_extra += extra;
        out.solve = hit_solver::solve_slot(hs, selector_.slot(), launch_delay);
        if (!out.solve.ok) break;
      }
      // 统一预测时刻选板：在**最终命中时刻**比较全部板真实投影面积与
      // 可攻击性（每帧只推进一次确认链）。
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
      if (target_slot != (out.solve.ok ? out.solve.slot : -1)) {
        // 目标板改变：同一命中时刻口径重解该板（选板与弹道同一块板），
        // 并做一次到达约束复核（换板后到不了则顺延、重解，有界一次）。
        out.solve = hit_solver::solve_slot(hs, target_slot, launch_delay);
        if (out.solve.ok) {
          const double ay2 =
              std::atan2(out.solve.aim_point.y(), out.solve.aim_point.x());
          const double t_rem2 = (in.latency - feedback_age) + launch_delay +
                                out.solve.t_flight;
          const double t_slew2 =
              std::hypot(plate_value::wrap_pi(ay2 - gimbal_yaw_now),
                         out.solve.pitch_angle - gimbal_pitch_now) /
              kGimbalSlewRate;
          const double extra2 =
              std::min(t_slew2 - t_rem2, kMaxArrivalDelayS - arrival_extra);
          if (extra2 > kArrivalTolS) {
            launch_delay += extra2;
            arrival_extra += extra2;
            out.solve = hit_solver::solve_slot(hs, target_slot, launch_delay);
          }
        }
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
      // 记录本帧命令（下一帧把图像时刻反馈角按此方向限速外推到当前）。
      prev_cmd_yaw_ = aim_yaw;
      prev_cmd_pitch_ = aim_pitch;
      has_prev_cmd_ = true;
    }
    // 命中判定：暂保留 main 固定 yaw/pitch 容差门（矩形弹道命中判定已
    // 实现为诊断量 geom_hit——过度收紧门控会把开火占空比打塌，待中心/
    // 相位误差标定后再切换）。
    bool geom_hit = false;  // 诊断：发射方向抛物线是否穿过最终预测时刻板矩形
    if (out.solve.ok) {
      const double t_to_fire = in.latency + launch_delay;  // 图像时刻→发射
      const double max_step = kGimbalSlewRate * std::max(t_to_fire, 0.0);
      const double fire_yaw =
          gimbal_yaw_now + std::clamp(plate_value::wrap_pi(aim_yaw -
                                                           gimbal_yaw_now),
                                      -max_step, max_step);
      const double fire_pitch =
          gimbal_pitch_now +
          std::clamp(aim_pitch - gimbal_pitch_now, -max_step, max_step);
      const Eigen::Vector3d dir(std::cos(fire_pitch) * std::cos(fire_yaw),
                                std::cos(fire_pitch) * std::sin(fire_yaw),
                                std::sin(fire_pitch));
      const hit_solver::PlatePose pose =
          hit_solver::plate_pose(hs, out.solve.lead_time, target_slot);
      // 抛物线：p(t) = muzzle + v₀·dir·t + ½g·t²；解与板面 (pose.position,
      // pose.front_normal) 的交点，取正根，判板内区域。板面近似竖直时
      // g·n≈0（二次项退化）退化为一次方程。
      const Eigen::Vector3d g(0.0, 0.0, -hit_solver::kGravity);
      const double a = 0.5 * g.dot(pose.front_normal);
      const double b = in.bullet_speed * dir.dot(pose.front_normal);
      const double c = (in.muzzle - pose.position).dot(pose.front_normal);
      double t_hit = -1.0;
      if (std::abs(a) > 1e-12) {
        const double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0) t_hit = (-b + std::sqrt(disc)) / (2.0 * a);
      } else if (std::abs(b) > 1e-12) {
        t_hit = -c / b;  // 板面近似竖直：一次方程
      }
      if (t_hit > 0.0) {
        const Eigen::Vector3d hit =
            in.muzzle + in.bullet_speed * t_hit * dir +
            0.5 * g * t_hit * t_hit;
        geom_hit = true;
        for (int k = 0; k < 4; ++k) {
          const Eigen::Vector3d edge =
              pose.corners[(k + 1) % 4] - pose.corners[k];
          if (edge.cross(hit - pose.corners[k]).dot(pose.front_normal) <
              -1e-9) {
            geom_hit = false;
            break;
          }
        }
      }
    }
    const double yaw_err =
        std::abs(plate_value::wrap_pi(aim_yaw - gimbal_yaw_now));
    const double pitch_err = std::abs(aim_pitch - gimbal_pitch_now);
    const double yaw_tol =
        keep ? kFireGimbalYawTol * kFireKeepRatio : kFireGimbalYawTol;
    const double pitch_tol =
        keep ? kFireGimbalPitchTol * kFireKeepRatio : kFireGimbalPitchTol;
    const double sigma_tol =
        keep ? kMaxFireAimSigma * kFireKeepRatio : kMaxFireAimSigma;
    const double rate_tol = keep ? kMaxGimbalResidualRate * kFireKeepRatio
                                 : kMaxGimbalResidualRate;
    // 开火速率门：差分无效 → 残余角速度未知，禁止放行；确认计数不足
    // （单帧低速不算到位）→ 继续等连续有效低速反馈；有效差分超门 →
    // 云台仍在运动。已确认到位后只看本帧有效差分，EMA 长尾不参与。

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
    } else if (!rate_valid_ || settled_ < kGimbalSettleFrames ||
               raw_rate_ > rate_tol) {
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
    out.geom_hit = geom_hit;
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
  // 云台残余角速度（反馈差分 + EMA 诊断 + 连续有效低速确认）。
  double rate_yaw_ = 0.0;
  double rate_pitch_ = 0.0;
  double raw_rate_ = 0.0;
  int settled_ = 0;
  bool rate_valid_ = false;   // 本帧反馈差分是否可信（首帧/dt 异常/缺失=否）
  bool has_prev_gimbal_ = false;
  double prev_yaw_ = 0.0;
  double prev_pitch_ = 0.0;
  // 上一帧命令角（把图像时刻反馈角限速外推到当前时刻用）。
  bool has_prev_cmd_ = false;
  double prev_cmd_yaw_ = 0.0;
  double prev_cmd_pitch_ = 0.0;
  bool was_delaying_ = false;   // [arrive] 顺延事件诊断状态
  int last_chosen_slot_ = -1;   // [switch] area 事件日志状态
  double last_chosen_area_ = 0.0;
};

}  // namespace rotating_fire
}  // namespace training
