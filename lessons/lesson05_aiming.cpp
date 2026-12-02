#include "lessons.hpp"
#include "hit_solver.hpp"
#include "plate_value.hpp"
#include "takeover.hpp"

#include <deque>
#include <filesystem>
#include <fstream>
#include <vector>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace training {
// 第五讲：弹道解算。
//
// 输入：target（第四讲输出）、timestamp（图像时刻）、bullet_speed（m/s）。
// 输出：Command——control 表示请求云台跟随（无法产生安全解时为 false）；
// shoot 表示请求发射（IO 层仍做最终门控）；yaw/pitch 为世界/IMU 参考系
// 下的绝对角（rad）。

namespace {
// 云台安装仰角 25°：枪口实际仰角 = Command.pitch + 25°。
constexpr double kMountPitch = 25.0 * kPi / 180.0;  // rad

// 云台零位朝向模型 -Z（世界系 +y），命令角需减去 90°。
constexpr double kYawFrameOffset = -kPi / 2.0;  // rad

// 真空抛物线弹道（无气动阻力）。
constexpr double kGravity = 9.81;  // m/s^2

// 管道延迟估计（仿真实测调定）。
constexpr double kExtraLeadTime = 0.07;  // s

// 门控阈值。
constexpr double kMinRange = 0.3;        // m
constexpr double kMaxRange = 15.0;       // m
constexpr double kMaxPitch = 0.785;      // rad，云台 ±45°
constexpr double kMaxTrackSpeed = 1.2;   // m/s，训练场景目标速度上限，防跟踪尖峰
constexpr double kMaxTrackAccel = 3.0;   // m/s^2，加速度异常时认为跟踪不可信
constexpr int kFireStableFrames = 3;     // 连续有效帧后才允许开火

// ---------------- 射击门控（RM 路径）----------------
// 射击与观测状态分离：模型可信且预测命中条件有效即可连续开火。
//   kMaxFireAimSigma：命中点预测不确定度上限（板高 60 mm，1σ 留裕量）；
//   云台对准门：云台大幅运动（接管切换/恢复）时不开火，误差阈值按
//   跟踪滞后 ≈ 指令速率 × 伺服滞后估算。
constexpr double kMaxFireAimSigma = 0.05;                 // m
constexpr double kFireGimbalYawTol = 0.10;                // rad
constexpr double kFireGimbalPitchTol = 0.06;              // rad
// 开火门控滞回系数：进入开火用基值门，保持开火放宽到 kFireKeepRatio 倍，
// 防止反馈抖动与置信度抖动在门限附近无故中断射击。
constexpr double kFireKeepRatio = 1.5;

// 静止目标命令死区：抑制 PnP 噪声造成的 0.0x 度抖动，目标静止时保持
// 上一帧命令。
constexpr double kStaticSpeed = 0.05;    // m/s
constexpr double kStaticAccel = 0.3;     // m/s^2
constexpr double kStaticYawDeadband = 0.10 * kPi / 180.0;    // rad
constexpr double kStaticPitchDeadband = 0.08 * kPi / 180.0;  // rad

// ---------------- 抽动事件日志 ----------------
// 环形缓冲 64 帧；相邻帧发送指令 |Δyaw| 或 |Δpitch| > kTwitchThreshold
// 时把触发前后各 20 帧导出到 /tmp/hnurm_diag/event_*.csv。
constexpr double kTwitchThreshold = 3.0 * kPi / 180.0;  // rad
constexpr double kTwitchCooldown = 1.0;                 // s，两次导出最小间隔

struct TwitchEventLog {
  struct Frame {
    double t_s = 0, fresh = 0, lambda = 0, rm_valid = 0;
    double rm_residual = 0, rm_omega = 0, rm_theta = 0;
    double ca_x = 0, ca_y = 0, ca_z = 0, rm_x = 0, rm_y = 0, rm_z = 0;
    double aim_x = 0, aim_y = 0, aim_z = 0;
    double pre_yaw = 0, pre_pitch = 0, post_yaw = 0, post_pitch = 0;
    double gim_yaw = 0, gim_pitch = 0;
    double turning = 0, t_turn = 0;
    double fire_reason = 0;
  };
  std::deque<Frame> ring;      // 最近 64 帧
  std::deque<Frame> pending;   // 触发后待补的 20 帧
  int pending_left = 0;
  bool has_last = false;
  double last_post_yaw = 0, last_post_pitch = 0;
  TimePoint last_trigger{};
  TimePoint first_t{};
  bool has_t0 = false;

  double t_of(TimePoint t) {
    if (!has_t0) {
      first_t = t;
      has_t0 = true;
    }
    return std::chrono::duration<double>(t - first_t).count();
  }

  void push(const Frame& f) {
    ring.push_back(f);
    while (ring.size() > 64) ring.pop_front();
    if (pending_left > 0) {
      pending.push_back(f);
      --pending_left;
      if (pending_left == 0) dump();
    }
    // 触发判定：限速后发送指令的相邻帧跳变。
    if (has_last) {
      const double dyaw = std::abs(takeover::wrap_pi(f.post_yaw - last_post_yaw));
      const double dpitch = std::abs(f.post_pitch - last_post_pitch);
      const bool cooldown_ok =
          last_trigger.time_since_epoch().count() == 0 ||
          std::chrono::duration<double>(Clock::now() - last_trigger).count() >=
              kTwitchCooldown;
      if ((dyaw > kTwitchThreshold || dpitch > kTwitchThreshold) && cooldown_ok) {
        last_trigger = Clock::now();
        pending.clear();
        pending_left = 20;
        if (pending_left == 0) dump();
      }
    }
    last_post_yaw = f.post_yaw;
    last_post_pitch = f.post_pitch;
    has_last = true;
  }

  void dump() {
    static int event_seq = 0;
    const auto run_id = std::chrono::duration_cast<std::chrono::seconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    std::filesystem::create_directories("/tmp/hnurm_diag");
    const std::string path = "/tmp/hnurm_diag/event_" + std::to_string(run_id) +
                             "_" + std::to_string(event_seq++) + ".csv";
    std::ofstream out(path);
    out << "t_s,fresh,lambda,rm_valid,rm_residual,rm_omega,rm_theta,"
           "ca_x,ca_y,ca_z,rm_x,rm_y,rm_z,aim_x,aim_y,aim_z,"
           "pre_yaw,pre_pitch,post_yaw,post_pitch,gim_yaw,gim_pitch,"
           "turning,t_turn,fire_reason\n";
    out << std::fixed << std::setprecision(6);
    for (const Frame& f : ring) {
      out << f.t_s << ',' << f.fresh << ',' << f.lambda << ','
          << f.rm_valid << ',' << f.rm_residual << ',' << f.rm_omega << ','
          << f.rm_theta << ',' << f.ca_x << ',' << f.ca_y << ',' << f.ca_z
          << ',' << f.rm_x << ',' << f.rm_y << ',' << f.rm_z << ',' << f.aim_x
          << ',' << f.aim_y << ',' << f.aim_z << ',' << f.pre_yaw << ','
          << f.pre_pitch << ',' << f.post_yaw << ',' << f.post_pitch << ','
          << f.gim_yaw << ',' << f.gim_pitch << ',' << f.turning << ','
          << f.t_turn << ',' << f.fire_reason << '\n';
    }
    for (const Frame& f : pending) {
      out << f.t_s << ',' << f.fresh << ',' << f.lambda << ','
          << f.rm_valid << ',' << f.rm_residual << ',' << f.rm_omega << ','
          << f.rm_theta << ',' << f.ca_x << ',' << f.ca_y << ',' << f.ca_z
          << ',' << f.rm_x << ',' << f.rm_y << ',' << f.rm_z << ',' << f.aim_x
          << ',' << f.aim_y << ',' << f.aim_z << ',' << f.pre_yaw << ','
          << f.pre_pitch << ',' << f.post_yaw << ',' << f.post_pitch << ','
          << f.gim_yaw << ',' << f.gim_pitch << ',' << f.turning << ','
          << f.t_turn << ',' << f.fire_reason << '\n';
    }
    std::cout << "[twitch] event dumped: " << path << "\n";
  }
};

// ---------------- 开火中断原因分类与日志 ----------------
// 区分弹道失败、目标身份变化、模型失效、云台未到位、射击冷却与状态机
// 切换；每次开火状态改变时记录首要原因与上一状态持续时间。
enum class FireOffReason {
  FIRING = 0,        // 开火条件全部满足
  INPUT_GATE = 1,    // 输入门控（距离/年龄/速度/加速度/可达性 fail()）
  NOT_ENGAGED = 2,   // RM 未接管（CA 路径）
  BALLISTIC = 3,     // 弹道失败（solved 无效/命中时刻越过窗口/板外）
  MODEL_INVALID = 4, // RM 模型失效（rm_predict_ok 过期等）
  AIM_SIGMA = 5,     // 命中点不确定度超限
  GIMBAL = 6,        // 云台未对准真实瞄准点
  UNSTABLE = 7,      // 连续有效帧不足/帧间隔中断
  SWITCHING = 8,     // 预测换板转动期（计划内停火；由弹道/对准门自然挡住）
};

const char* fire_reason_name(FireOffReason r) {
  switch (r) {
    case FireOffReason::FIRING: return "FIRING";
    case FireOffReason::INPUT_GATE: return "INPUT_GATE";
    case FireOffReason::NOT_ENGAGED: return "NOT_ENGAGED";
    case FireOffReason::BALLISTIC: return "BALLISTIC";
    case FireOffReason::MODEL_INVALID: return "MODEL_INVALID";
    case FireOffReason::AIM_SIGMA: return "AIM_SIGMA";
    case FireOffReason::GIMBAL: return "GIMBAL";
    case FireOffReason::UNSTABLE: return "UNSTABLE";
    case FireOffReason::SWITCHING: return "SWITCHING";
  }
  return "?";
}

// 文件级状态：当前原因 + 切换时刻（供 twitch 与转换日志使用）。
int g_fire_reason = 0;
std::chrono::steady_clock::time_point g_fire_reason_tp{};

void log_fire_reason(FireOffReason r) {
  const int ri = static_cast<int>(r);
  if (ri == g_fire_reason) return;
  const double dur = g_fire_reason_tp.time_since_epoch().count() != 0
                         ? std::chrono::duration<double>(
                               Clock::now() - g_fire_reason_tp)
                               .count()
                         : 0.0;
  std::cout << "[fire] -> " << fire_reason_name(r) << " (prev="
            << fire_reason_name(static_cast<FireOffReason>(g_fire_reason))
            << " dur=" << dur << "s)\n";
  g_fire_reason = ri;
  g_fire_reason_tp = Clock::now();
}

TwitchEventLog& twitch_log() {
  static TwitchEventLog log;
  return log;
}
}  // namespace

Command lesson05_aiming(const Target& target, TimePoint timestamp,
                        double bullet_speed, double gimbal_yaw_rad,
                        double gimbal_pitch_rad) {
  // 连续有效帧计数：目标丢失/时间跳变后重新计数。
  static int stable_frames = 0;
  static TimePoint last_call{};
  static bool has_last_command = false;
  static double last_yaw = 0.0;
  static double last_pitch = 0.0;
  // 软失败：当帧不给指令但不打断 stable_frames——门控失败多为单帧尖峰，
  // 下一帧即恢复；重置计数会让每个尖峰再禁射 3 帧。
  const auto fail = []() {
    has_last_command = false;
    log_fire_reason(FireOffReason::INPUT_GATE);
    return Command{};
  };

  // 1. 输入门控：弹速、位置、速度都必须是有限值。
  if (!std::isfinite(bullet_speed) || bullet_speed <= 0.0) return fail();
  if (!target.position.allFinite() || !target.velocity.allFinite() ||
      !target.acceleration.allFinite()) {
    return fail();
  }

  const TimePoint now = Clock::now();
  const double age = std::chrono::duration<double>(now - timestamp).count();
  if (!(age >= 0.0) || age > 0.5) return fail();

  const double dt_frame =
      last_call.time_since_epoch().count() != 0
          ? std::chrono::duration<double>(now - last_call).count()
          : 0.0;
  const bool continuous = dt_frame > 0.0 && dt_frame < 0.2;
  last_call = now;
  if (!continuous) {
    stable_frames = 0;
    has_last_command = false;
  }

  // Target 相对云台原点；枪口偏移用世界系常量近似。
  const Eigen::Vector3d muzzle_offset(0.011, 0.0, 0.110);
  const Eigen::Vector3d p_muzzle = target.position - muzzle_offset;
  const Eigen::Vector3d v_target = target.velocity;
  const Eigen::Vector3d a_target = target.acceleration;

  // 2. 距离门控（枪口到目标的水平距离粗筛）。
  const double d0 = std::hypot(p_muzzle.x(), p_muzzle.y());
  if (d0 < kMinRange || d0 > kMaxRange) return fail();

  // 3. 目标在“图像年龄 + 管道延迟 + 弹丸飞行时间”内继续运动。
  //    线性模式（静止/平移）：p + v·T + ½a·T²，3 次定点迭代
  //    （收敛因子 ≈ |v|/v₀ ≪ 1），每次从原始 p_muzzle 重算避免 v·t 重复累加。
  //    整车模式：弹道与旋转运动联立解算（hit_solver.hpp），
  //    直接解不动点 t* = g(P_target(t*), v₀)，一次给出命中点与仰角；
  //    预测时刻 = 图像时刻 + age + kExtraLeadTime + t_flight = 弹丸实际抵达时刻，
  //    固定提前量只作管道延迟估计，不与飞行时间混用。
  const bool vehicle_mode = target.has_vehicle && target.plate_count > 0 &&
                            std::isfinite(target.yaw) &&
                            std::isfinite(target.omega) &&
                            std::isfinite(target.radius) && target.radius > 0.0;
  // 3a. 线性（CA）命中点：p + v·T + ½a·T²，3 次定点迭代。
  double t_flight = p_muzzle.norm() / bullet_speed;
  double lead_time = 0.0;
  Eigen::Vector3d aim_ca = p_muzzle;
  {
    const auto predict_aim = [&](double lead) {
      return p_muzzle + v_target * lead + 0.5 * a_target * lead * lead;
    };
    for (int i = 0; i < 3; ++i) {
      const double lead = age + t_flight + kExtraLeadTime;
      aim_ca = predict_aim(lead);
      const double dd = std::hypot(aim_ca.x(), aim_ca.y());
      const double zz = aim_ca.z();
      const double pp =
          std::atan2(zz + 0.5 * kGravity * t_flight * t_flight, dd);
      const double cos_phi = std::cos(pp);
      if (!(std::abs(cos_phi) > 1e-6)) return fail();
      t_flight = dd / (bullet_speed * cos_phi);
    }
    // 用最终的 t_flight 把线性命中点对齐一次。
    aim_ca = predict_aim(age + t_flight + kExtraLeadTime);
  }
  // 3b. 旋转模型（RM）命中点。选板解（PlateLock）只用于首次锁定 A；
  //     一旦预测换板控制器持有槽位，本帧不再跑选板解——切换期间旧选板
  //     逻辑不得把目标抢回 A，后续瞄准一律由固定槽位解给出。
  Eigen::Vector3d aim_rm = aim_ca;
  hit_solver::Result solved;
  hit_solver::Input solve_in;
  // 命中板身份锁定（仅初始锁定用）。
  static hit_solver::PlateLock rm_plate_lock;
  static bool prev_rm_engaged = false;
  static plate_value::SwitchController switch_ctrl;
  if (vehicle_mode) {
    solve_in.muzzle = muzzle_offset;  // 枪口在云台原点系的位置（只处理一次）
    solve_in.center = target.center;
    solve_in.center_velocity = target.center_velocity;
    solve_in.radius = target.radius;
    solve_in.theta_now = target.yaw;
    solve_in.omega = target.omega;
    solve_in.alpha = target.rm_alpha;
    solve_in.plate_count = target.plate_count;
    solve_in.bullet_speed = bullet_speed;
    solve_in.latency = age + kExtraLeadTime;
    solve_in.sigma_center = target.rm_center_sigma;
    solve_in.sigma_radius = target.rm_radius_sigma;
    solve_in.sigma_theta = target.rm_theta_sigma;
    solve_in.sigma_omega = target.rm_omega_sigma;
    if (!prev_rm_engaged || !switch_ctrl.locked()) {
      solved = hit_solver::solve(solve_in, &rm_plate_lock);
      if (solved.ok) aim_rm = solved.aim_point;
    }
  }
  // 3c. 输出选择：禁止把可能属于不同板的命中点做三维融合——λ 连续
  //     爬升/衰减作为证据度量，输出为单模型真实板命中点（λ≥0.7 切入
  //     RM、<0.3 切回 CA，迟滞防抖），切换由限速器在控制层平滑。
  static takeover::Blender blender;
  // TURNING（预测换板转动期）期间 CA/RM 命中点偏离是"计划内提前转向"，
  // 不作接管证据（模型健康仍由残差/圆心/ω 稳定门把关），防 Blender 把
  // 换板转向误判为 RM 失稳。
  static bool prev_switch_turning = false;
  const double ca_rm_dist_raw =
      vehicle_mode && solved.ok ? (aim_rm - aim_ca).norm() : 0.0;
  const double ca_rm_dist = prev_switch_turning ? 0.0 : ca_rm_dist_raw;
  const double lambda = blender.update(
      dt_frame, target.rm_valid, target.rm_predict_ok, target.center,
      target.omega, target.rm_residual, ca_rm_dist, target.fresh_observation);
  static bool rm_engaged = false;
  rm_engaged = vehicle_mode &&
               ((rm_engaged && lambda >= 0.3) || (!rm_engaged && lambda >= 0.7));

  // 3c2. 预测换板（RM 接管中）：攻击前板 A，用统一相位模型提前预测旋转
  //      方向上的后板 B；迭代计算云台转动时间并反求最佳启动时机（同一
  //      命中时刻下 B 与 A 的有效可击打面积相当）。到启动时机锁定 B、云台
  //      连续转向 B 的预测位置（每帧以剩余转动时间重新弹道解算）；切换
  //      期间原选板逻辑不介入，目标槽位不跳变。初始锁定仅首次接管时用
  //      一次选板解。
  if (rm_engaged && !prev_rm_engaged) {
    rm_plate_lock.reset();
    switch_ctrl.reset();
  }
  prev_rm_engaged = rm_engaged;
  bool switch_turning = false;  // 本帧是否处于预测换板转动期
  if (rm_engaged && vehicle_mode) {
    if (!switch_ctrl.locked()) {
      const hit_solver::Result acquire = hit_solver::solve(solve_in, &rm_plate_lock);
      if (acquire.ok) switch_ctrl.set_locked(rm_plate_lock.slot);
    }
    if (switch_ctrl.locked()) {
      plate_value::Input pv_in;
      pv_in.center = target.center;
      pv_in.muzzle = muzzle_offset;
      pv_in.theta_now = target.yaw;
      pv_in.omega = target.omega;
      pv_in.alpha = target.rm_alpha;
      pv_in.radius = target.radius;
      pv_in.plate_count = target.plate_count;
      pv_in.sigma_center = target.rm_center_sigma;
      pv_in.sigma_radius = target.rm_radius_sigma;
      pv_in.sigma_theta = target.rm_theta_sigma;
      pv_in.sigma_omega = target.rm_omega_sigma;
      pv_in.bullet_speed = bullet_speed;
      pv_in.latency = solve_in.latency;
      // 云台反馈角是命令参考系（bearing + kYawFrameOffset、pitch + 安装
      // 仰角），转回世界口径（solve_slot 的 pitch_angle 口径）。
      pv_in.gimbal_bearing_rad = gimbal_yaw_rad - kYawFrameOffset;
      pv_in.gimbal_pitch_rad = gimbal_pitch_rad + kMountPitch;
      int target_slot = -1;
      double fire_offset = 0.0;
      const auto sw_phase =
          switch_ctrl.update(pv_in, dt_frame, &target_slot, &fire_offset);
      switch_turning =
          sw_phase == plate_value::SwitchController::Phase::TURNING;
      prev_switch_turning = switch_turning;
      // 瞄准 = 目标槽位的固定槽位弹道解（到达后以命中时刻重新解算；
      // TURNING 期 fire_offset = 剩余转动时间，瞄准点预测到到达时刻）。
      const hit_solver::Result pinned =
          hit_solver::solve_slot(solve_in, target_slot, fire_offset);
      if (pinned.ok) {
        solved = pinned;
        aim_rm = pinned.aim_point;
      }
    }
  }

  Eigen::Vector3d p_aim = aim_ca;
  // RM 接管时俯仰角/飞行时间必须用同一解算结果（混用 CA 的 t_flight
  // 会使旋转靶垂直方向系统性偏弹）。
  if (rm_engaged && solved.ok) {
    p_aim = aim_rm;
    t_flight = solved.t_flight;
  }
  const double d = std::hypot(p_aim.x(), p_aim.y());
  const double z = p_aim.z();
  const double phi = rm_engaged && solved.ok
                         ? solved.pitch_angle
                         : std::atan2(z + 0.5 * kGravity * t_flight * t_flight, d);
  lead_time = age + t_flight + kExtraLeadTime;

  // 4. 可达性与距离门控：判别式 < 0 表示弹速够不到。
  const double v2 = bullet_speed * bullet_speed;
  const double discriminant =
      v2 * v2 - kGravity * (kGravity * d * d + 2.0 * z * v2);
  if (!(discriminant >= 0.0)) return fail();
  if (!std::isfinite(t_flight) || !(t_flight > 0.0)) return fail();
  if (d < kMinRange || d > kMaxRange) return fail();

  // 5. 输出角与限幅。
  Command command;
  const double target_bearing = std::atan2(p_aim.y(), p_aim.x());
  // 真实瞄准点（限速前）：开火对准门以它衡量云台是否到位——限速输出与
  // 云台反馈同向滞后会掩盖"尚未到位"，用真实瞄准点才能正确判未到位。
  const double desired_yaw = target_bearing + kYawFrameOffset;
  const double desired_pitch = phi - kMountPitch;
  command.yaw = desired_yaw;
  command.pitch = desired_pitch;
  if (!std::isfinite(command.yaw) || !std::isfinite(command.pitch)) {
    return fail();
  }
  if (std::abs(command.pitch) > kMaxPitch) return fail();

  // 6. 速度/加速度尖峰门控：挡住跟踪器坏状态。
  if (v_target.norm() > kMaxTrackSpeed) return fail();
  if (a_target.norm() > kMaxTrackAccel) return fail();

  // 7. 静止目标命令死区：抑制 PnP 毫米级噪声造成的 0.0x 度抖动。
  const bool nearly_static =
      v_target.norm() < kStaticSpeed && a_target.norm() < kStaticAccel;
  if (has_last_command && nearly_static &&
      std::abs(command.yaw - last_yaw) < kStaticYawDeadband &&
      std::abs(command.pitch - last_pitch) < kStaticPitchDeadband) {
    command.yaw = last_yaw;
    command.pitch = last_pitch;
  } else {
    last_yaw = command.yaw;
    last_pitch = command.pitch;
    has_last_command = true;
  }

  // 8. 最终指令限速：任何模型切换/预测跳变不得产生瞬时大幅转向。
  //    RM 接管时锚定云台反馈角（防限速器状态与云台实际位置脱节）；
  //    CA 路径保持上一帧限幅输出锚定。
  static double limit_last_yaw = 0.0;
  static double limit_last_pitch = 0.0;
  const bool limiter_feedback =
      rm_engaged && std::isfinite(gimbal_yaw_rad) &&
      std::isfinite(gimbal_pitch_rad);
  if (continuous && dt_frame > 0.0) {
    if (limiter_feedback) {
      takeover::limit_command_rate(dt_frame, &command.yaw, &command.pitch,
                                   gimbal_yaw_rad, gimbal_pitch_rad, true,
                                   &limit_last_yaw, &limit_last_pitch);
    } else if (has_last_command) {
      takeover::limit_command_rate(dt_frame, &command.yaw, &command.pitch,
                                   0.0, 0.0, false, &limit_last_yaw,
                                   &limit_last_pitch);
    } else {
      limit_last_yaw = command.yaw;
      limit_last_pitch = command.pitch;
    }
  } else {
    limit_last_yaw = command.yaw;
    limit_last_pitch = command.pitch;
  }

  command.control = true;
  const bool stable = (++stable_frames >= kFireStableFrames);
  // 射击与观测状态分离只在 RM 路径启用；CA 路径保持 shoot = stable 连续
  // 帧门。门控以真实瞄准点衡量云台到位，进入/保持双阈值滞回；开火中断
  // 的首要原因逐帧分类记录（含上一状态持续时间），用于核查射击周期。
  static bool was_shooting = false;
  bool shoot = stable;
  FireOffReason fire_reason = FireOffReason::FIRING;
  if (rm_engaged) {
    if (!stable) {
      shoot = false;
      fire_reason = FireOffReason::UNSTABLE;
    } else if (!(solved.ok && solved.feasible)) {
      shoot = false;
      fire_reason = FireOffReason::BALLISTIC;
    } else if (!target.rm_predict_ok) {
      shoot = false;
      fire_reason = FireOffReason::MODEL_INVALID;
    } else if (solved.aim_sigma >
               (was_shooting ? kMaxFireAimSigma * kFireKeepRatio
                             : kMaxFireAimSigma)) {
      shoot = false;
      fire_reason = FireOffReason::AIM_SIGMA;
    }
    // 云台对准门（相对真实瞄准点，双阈值滞回；预测换板转动期未到位
    // 属于计划内转向，原因标注为 SWITCHING）。
    if (shoot && std::isfinite(gimbal_yaw_rad) &&
        std::isfinite(gimbal_pitch_rad)) {
      const double yaw_tol = was_shooting ? kFireGimbalYawTol * kFireKeepRatio
                                          : kFireGimbalYawTol;
      const double pitch_tol =
          was_shooting ? kFireGimbalPitchTol * kFireKeepRatio
                       : kFireGimbalPitchTol;
      const double gim_err_yaw =
          std::abs(takeover::wrap_pi(desired_yaw - gimbal_yaw_rad));
      const double gim_err_pitch = std::abs(desired_pitch - gimbal_pitch_rad);
      if (gim_err_yaw > yaw_tol || gim_err_pitch > pitch_tol) {
        shoot = false;
        fire_reason = switch_turning ? FireOffReason::SWITCHING
                                     : FireOffReason::GIMBAL;
      }
    }
  } else if (!stable) {
    fire_reason = FireOffReason::UNSTABLE;
  }
  command.shoot = shoot;
  was_shooting = shoot;
  log_fire_reason(fire_reason);

  // 8.5 抽动事件记录：限速后逐帧入环，触发时导出前后各 20 帧。
  {
    TwitchEventLog::Frame fr;
    fr.t_s = twitch_log().t_of(timestamp);
    fr.fresh = target.fresh_observation ? 1.0 : 0.0;
    fr.lambda = lambda;
    fr.rm_valid = target.rm_valid ? 1.0 : 0.0;
    fr.rm_residual = target.rm_residual;
    fr.rm_omega = target.omega;
    fr.rm_theta = target.yaw;
    fr.ca_x = aim_ca.x(); fr.ca_y = aim_ca.y(); fr.ca_z = aim_ca.z();
    fr.rm_x = aim_rm.x(); fr.rm_y = aim_rm.y(); fr.rm_z = aim_rm.z();
    fr.aim_x = p_aim.x(); fr.aim_y = p_aim.y(); fr.aim_z = p_aim.z();
    fr.pre_yaw = target_bearing + kYawFrameOffset;
    fr.pre_pitch = phi - kMountPitch;
    fr.post_yaw = command.yaw;
    fr.post_pitch = command.pitch;
    fr.gim_yaw = gimbal_yaw_rad;
    fr.gim_pitch = gimbal_pitch_rad;
    fr.turning =
        switch_ctrl.phase() == plate_value::SwitchController::Phase::TURNING
            ? 1.0
            : 0.0;
    fr.t_turn = switch_ctrl.turn_remaining();
    fr.fire_reason = static_cast<double>(g_fire_reason);
    twitch_log().push(fr);
  }

  const double drop = 0.5 * kGravity * t_flight * t_flight;
  const double age_ms = age * 1000.0;
  static int counter = 0;
  if (++counter % 30 == 0) {
    std::cout << std::fixed << std::setprecision(3)
              << "p_muzzle=(" << p_muzzle.x() << ", " << p_muzzle.y()
              << ", " << p_muzzle.z() << ")"
              << " p_aim=(" << p_aim.x() << ", " << p_aim.y() << ", "
              << p_aim.z() << ")"
              << " d_aim=" << d
              << " age=" << age_ms << "ms"
              << " lead_t=" << lead_time << "s"
              << " v=" << v_target.norm()
              << " a=" << a_target.norm()
              << " bearing=" << target_bearing * 180.0 / kPi << "deg"
              << " yaw=" << command.yaw * 180.0 / kPi << "deg"
              << " phi=" << phi * 180.0 / kPi << "deg"
              << " t=" << t_flight << "s"
              << " drop=" << drop * 1000.0 << "mm"
              << " pitch=" << command.pitch * 180.0 / kPi << "deg"
              << " lambda=" << lambda << " rm=" << (target.rm_valid ? 1 : 0)
              << " sw=" << static_cast<int>(switch_ctrl.phase())
              << " a=" << switch_ctrl.slot_a()
              << " b=" << switch_ctrl.slot_b()
              << " turn=" << switch_ctrl.turn_remaining()
              << " fire=" << fire_reason_name(
                                static_cast<FireOffReason>(g_fire_reason))
              << " shoot=" << command.shoot << "\n";
  }

  return command;
}
}  // namespace training
