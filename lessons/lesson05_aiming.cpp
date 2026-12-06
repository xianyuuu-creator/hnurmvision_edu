#include "lessons.hpp"
#include "hit_solver.hpp"
#include "plate_value.hpp"
#include "rotating_fire.hpp"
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
// RM 脱离迟滞：射击状态机只在连续脱离 ≥ 该帧数后重置（旋转靶转到背面/
// 漏检会让单帧预测过期，单帧脱离不重置板锁与对准状态，恢复后无缝继续）。
constexpr int kRmDisengageHoldFrames = 10;  // 帧，≈0.33 s @30 Hz

// 门控阈值。
constexpr double kMinRange = 0.3;        // m
constexpr double kMaxRange = 15.0;       // m
constexpr double kMaxPitch = 0.785;      // rad，云台 ±45°
constexpr double kMaxTrackSpeed = 1.2;   // m/s，训练场景目标速度上限，防跟踪尖峰
constexpr double kMaxTrackAccel = 3.0;   // m/s^2，加速度异常时认为跟踪不可信
constexpr int kFireStableFrames = 3;     // 连续有效帧后才允许开火（三帧初始
                                         // 稳定保护保留；中断判定上界 0.5 s
                                         // 对齐图像年龄门，防帧率波动误重置）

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

  }
  return "?";
}

const char* rf_phase_name(rotating_fire::FirePhase p) {
  switch (p) {
    case rotating_fire::FirePhase::AIMING: return "AIMING";
    case rotating_fire::FirePhase::READY: return "READY";
    case rotating_fire::FirePhase::FIRING: return "FIRING";
    case rotating_fire::FirePhase::TRACKING: return "TRACKING";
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
  // 首次开火延迟诊断（一次性打印）：首个 control=true 帧（开火条件首次
  // 满足）→ 首个 shoot=true 帧的墙钟时间；减去三帧初始稳定保护即"开火
  // 条件满足后到实际发射的额外等待"。
  static bool first_control_seen = false;
  static TimePoint first_control_tp{};
  static bool first_shot_reported = false;
  // 软失败：当帧不给指令但不打断 stable_frames——门控失败多为单帧尖峰，
  // 下一帧即恢复；重置计数会让每个尖峰再禁射 3 帧。fail(why) 带原因
  // 标签：原因变化时打一行 [fail]，定位 control=false 的来源（选板无关
  // 的输入门控/俯仰限幅/跟踪尖峰等）。
  const auto fail = [](const char* why) {
    static const char* last_why = nullptr;
    if (last_why != why) {
      std::cout << "[fail] " << why << "\n";
      last_why = why;
    }
    has_last_command = false;
    log_fire_reason(FireOffReason::INPUT_GATE);
    return Command{};
  };

  // 1. 输入门控：弹速、位置、速度都必须是有限值。
  if (!std::isfinite(bullet_speed) || bullet_speed <= 0.0)
    return fail("bullet_speed invalid");
  if (!target.position.allFinite() || !target.velocity.allFinite() ||
      !target.acceleration.allFinite()) {
    return fail("target state non-finite");
  }

  const TimePoint now = Clock::now();
  // dt 必须按"每次调用"计时（年龄门拒绝帧也推进 last_call）：llvmpipe
  // CPU 抢占时图像排队，age>0.5 的拒绝帧成串出现，但目标仍持续有效。
  // 若 last_call 只在年龄门通过后推进，突发后第一帧会把整个突发时长
  // 计进 dt，被误判为中断 → 清零重等三帧（目标有效、条件满足的连续
  // 帧被白白禁射）。首帧 dt=0 由下方 >0.0 判定挡住，首次锁定保护不变。
  const double dt_frame =
      last_call.time_since_epoch().count() != 0
          ? std::chrono::duration<double>(now - last_call).count()
          : 0.0;
  last_call = now;

  const double age = std::chrono::duration<double>(now - timestamp).count();
  if (!(age >= 0.0) || age > 0.5) return fail("image age out of range");

  // 连续有效帧判定：dt 必须为正且不超过中断上界。上界 0.5 s 对齐图像
  // 年龄门（age>0.5 本帧已拒）：0.2 s 会把低帧率下 llvmpipe 采集的正常
  // 节拍波动（实测 19 fps 下帧间隔波动到 0.45 s、目标仍持续有效）误判
  // 为中断，每次误判都重新经历三帧等待（E034 before 旋转日志：150 次
  // UNSTABLE 共 27.1 s）。真实中断（长时间无帧调用）仍清零重计，三帧
  // 初始稳定保护不变。
  const bool continuous = dt_frame > 0.0 && dt_frame < 0.5;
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
  if (d0 < kMinRange || d0 > kMaxRange) return fail("initial range gate");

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
      if (!(std::abs(cos_phi) > 1e-6)) return fail("ballistic cos_phi");
      t_flight = dd / (bullet_speed * cos_phi);
    }
    // 用最终的 t_flight 把线性命中点对齐一次。
    aim_ca = predict_aim(age + t_flight + kExtraLeadTime);
  }
  // 3b. 旋转模型（RM）命中点。旋转靶的选板/预测/弹道/开火已拆入独立
  //     模块 rotating_fire；本处的无锁选板解只作未接管时的回退（ca_rm_dist
  //     证据与展示用），一旦模块持有板身份，本帧不再跑选板解——切换期间
  //     旧选板逻辑不得把目标抢回 B 之外的板。
  Eigen::Vector3d aim_rm = aim_ca;
  hit_solver::Result solved;
  hit_solver::Input solve_in;
  static bool prev_rm_engaged = false;
  static rotating_fire::Controller rf_ctrl;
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
    if (!prev_rm_engaged || !rf_ctrl.locked()) {
      solved = hit_solver::solve(solve_in, nullptr);
      if (solved.ok) aim_rm = solved.aim_point;
    }
  }
  // 3c. 输出选择：禁止把可能属于不同板的命中点做三维融合——λ 连续
  //     爬升/衰减作为证据度量，输出为单模型真实板命中点（λ≥0.7 切入
  //     RM、<0.3 切回 CA，迟滞防抖），切换由限速器在控制层平滑。
  static takeover::Blender blender;
  // 换板转向期（云台未对准新命中点）CA/RM 命中点偏离是"选板切换后的
  // 云台转场"，不作接管证据（模型健康仍由残差/圆心/ω 稳定门把关），
  // 防 Blender 把换板转向误判为 RM 失稳。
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

  // 3c2. 旋转靶射击决策模块（RM 接管中）：统一实际发射时刻与弹丸命中
  //      时刻；选板/预测/弹道/云台/开火始终用同一物理板身份；独立开火
  //      状态机（追踪/瞄准/待发/持续射击/换板，双阈值滞回）；按真实射击
  //      冷却周期持续发射。静止/平移路径不经过本模块。
  // 射击状态机只在**持续脱离**后才重置：旋转靶转到背面/漏检会让单帧
  // 预测过期（rm=0 一帧随即恢复），每帧重置会把板锁/选板状态/云台对准
  // 全部作废，开火占空比塌掉——单帧脱离保持状态，恢复后无缝继续。
  static int rm_disengaged_frames = 0;
  if (!rm_engaged) {
    ++rm_disengaged_frames;
  } else if (!prev_rm_engaged) {
    if (rm_disengaged_frames >= kRmDisengageHoldFrames) {
      rf_ctrl.reset();
    }
    rm_disengaged_frames = 0;
  }
  prev_rm_engaged = rm_engaged;
  bool switch_turning = false;  // 本帧是否处于预测换板转动期
  rotating_fire::Output rf_out;
  if (rm_engaged && vehicle_mode) {
    rotating_fire::Input rf_in;
    rf_in.center = target.center;
    rf_in.center_velocity = target.center_velocity;
    rf_in.muzzle = muzzle_offset;
    rf_in.theta_now = target.yaw;
    rf_in.omega = target.omega;
    rf_in.alpha = target.rm_alpha;
    rf_in.radius = target.radius;
    rf_in.plate_count = target.plate_count;
    rf_in.sigma_center = target.rm_center_sigma;
    rf_in.sigma_radius = target.rm_radius_sigma;
    rf_in.sigma_theta = target.rm_theta_sigma;
    rf_in.sigma_omega = target.rm_omega_sigma;
    rf_in.bullet_speed = bullet_speed;
    rf_in.latency = solve_in.latency;
    rf_in.gimbal_feedback_age = age;  // 反馈角是图像时刻的，到达判断需外推到当前
    rf_in.rm_predict_ok = target.rm_predict_ok;
    // 云台反馈角是命令参考系（bearing + kYawFrameOffset、pitch + 安装
    // 仰角），转回世界口径（solve_slot 的 pitch_angle 口径）。
    rf_in.gimbal_bearing_rad = gimbal_yaw_rad - kYawFrameOffset;
    rf_in.gimbal_pitch_rad = gimbal_pitch_rad + kMountPitch;
    rf_in.dt = dt_frame;
    for (int i = 0; i < 8; ++i)
      rf_in.plate_z_offset[i] =
          (i < target.plate_count) ? target.plate_z_offset[i] : 0.0;
    // 每块物理板的安装几何（车体坐标系角点；预测框/命中检查同源）。
    rf_in.geom = target.plate_geom;
    rf_out = rf_ctrl.update(rf_in);
    if (rf_out.solve.ok) {
      solved = rf_out.solve;
      aim_rm = solved.aim_point;
    }
    switch_turning = rf_out.phase == rotating_fire::FirePhase::AIMING &&
                      rf_out.stop_reason == rotating_fire::StopReason::GIMBAL;
  }
  prev_switch_turning = switch_turning;

  // 换板时间线日志（诊断：计划启动时刻、实际切换时刻、板身份一致性）。
  static rotating_fire::FirePhase prev_rf_phase = rotating_fire::FirePhase::AIMING;
  if (rm_engaged) {
    if (rf_out.phase != prev_rf_phase) {
      std::cout << "[switch] " << rf_phase_name(prev_rf_phase) << " -> "
                << rf_phase_name(rf_out.phase) << "\n";
    }
    prev_rf_phase = rf_out.phase;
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
  if (!(discriminant >= 0.0)) return fail("reachability discriminant");
  if (!std::isfinite(t_flight) || !(t_flight > 0.0))
    return fail("t_flight invalid");
  if (d < kMinRange || d > kMaxRange) return fail("range gate");

  // 5. 输出角与限幅。
  Command command;
  const double target_bearing = std::atan2(p_aim.y(), p_aim.x());
  // 真实瞄准点（限速前）：开火对准门以它衡量云台是否到位——限速输出与
  // 云台反馈同向滞后会掩盖"尚未到位"，用真实瞄准点才能正确判未到位。
  double desired_yaw = target_bearing + kYawFrameOffset;
  double desired_pitch = phi - kMountPitch;
  // 旋转靶：命令角 = 命中时刻瞄准角（无固定提前角）。仿真云台是匀速
  // 限速跟随器，稳态滞后≈0；大误差的追尾滞后由 rotating_fire 的到达
  // 约束调度消除（发射调度延迟顺延到云台到达后的命中时刻，弹道随预测
  // 时刻重解、板位置重新计算）。反馈开火门仍对真实命中时刻瞄准点
  // （target_bearing/phi）校验剩余误差。静止/平移路径不经过此分支，
  // 保持原样。
  if (rm_engaged && rf_out.solve.ok) {
    desired_yaw = rf_out.cmd_yaw + kYawFrameOffset;
    desired_pitch = rf_out.cmd_pitch - kMountPitch;
  }
  command.yaw = desired_yaw;
  command.pitch = desired_pitch;
  if (!std::isfinite(command.yaw) || !std::isfinite(command.pitch)) {
    return fail("command non-finite");
  }
  if (std::abs(command.pitch) > kMaxPitch) return fail("pitch limit");

  // 6. 速度/加速度尖峰门控：挡住跟踪器坏状态。
  if (v_target.norm() > kMaxTrackSpeed) return fail("track speed spike");
  if (a_target.norm() > kMaxTrackAccel) return fail("track accel spike");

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
  if (!first_control_seen) {
    first_control_seen = true;
    first_control_tp = now;
  }
  const bool stable = (++stable_frames >= kFireStableFrames);
  // 开火输出：旋转靶由 rotating_fire 模块给出（其内部状态机含进入/保持
  // 双阈值滞回、残余角速度门与真实射击冷却周期）；静止/平移保持原有
  // shoot = stable 连续帧门。两者只在 IO 层汇合。
  bool shoot = stable;
  FireOffReason fire_reason = FireOffReason::FIRING;
  if (rm_engaged) {
    shoot = rf_out.shoot;
    switch (rf_out.phase) {
      case rotating_fire::FirePhase::FIRING:
      case rotating_fire::FirePhase::TRACKING:
        fire_reason = FireOffReason::FIRING;
        break;
      default:
        switch (rf_out.stop_reason) {
          case rotating_fire::StopReason::BALLISTIC:
            fire_reason = FireOffReason::BALLISTIC;
            break;
          case rotating_fire::StopReason::IDENTITY:
            fire_reason = FireOffReason::MODEL_INVALID;
            break;
          case rotating_fire::StopReason::GIMBAL:
            fire_reason = FireOffReason::GIMBAL;
            break;
          case rotating_fire::StopReason::PREDICTION:
            fire_reason = FireOffReason::MODEL_INVALID;
            break;
          case rotating_fire::StopReason::UNSTABLE:
            fire_reason = FireOffReason::UNSTABLE;
            break;
          default:
            fire_reason = FireOffReason::FIRING;
            break;
        }
        break;
    }
  } else if (!stable) {
    fire_reason = FireOffReason::UNSTABLE;
  }
  command.shoot = shoot;
  if (!first_shot_reported && shoot) {
    first_shot_reported = true;
    const double first_fire_delay =
        std::chrono::duration<double>(now - first_control_tp).count();
    std::cout << "[firestat] first_shot delay=" << first_fire_delay
              << "s rm=" << (rm_engaged ? 1 : 0) << "\n";
  }
  log_fire_reason(fire_reason);

  // 旋转靶开火诊断：把本发的预测命中点/命中时刻/板身份随命令带出，
  // main 用 /tf 装甲板真值在命中时刻比对预测误差（分解相位/高度/时间）。
  if (command.shoot && rm_engaged && rf_out.solve.ok) {
    command.has_hit_prediction = true;
    command.hit_point_prediction = rf_out.solve.aim_point + muzzle_offset;
    command.hit_due_s = rf_out.t_hit;  // 图像时刻 → 命中时刻（s）
    command.hit_slot = rf_out.slot;
  }
  // 统一预测时刻：RM 接管时每帧带出弹道解的命中时刻与板槽位，画面
  // 预测框与该时刻对齐（预测框与弹道/开火同一块板、同一命中时刻）。
  if (rm_engaged && rf_out.solve.ok) {
    command.has_rm_aim = true;
    command.rm_aim_lead_s = rf_out.solve.lead_time;
    command.rm_aim_slot = rf_out.slot;
  }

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
        (rf_out.phase == rotating_fire::FirePhase::AIMING &&
         rf_out.stop_reason == rotating_fire::StopReason::GIMBAL)
            ? 1.0
            : 0.0;
    fr.t_turn = rf_out.fire_offset;  // 到达约束顺延量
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
              << " rf=" << static_cast<int>(rf_out.phase)
              << " slot=" << rf_out.slot
              << " area=" << rf_out.locked_area
              << " off=" << rf_out.fire_offset
              << " los=(" << rf_out.los_yaw_rate * 180.0 / kPi << ","
              << rf_out.los_pitch_rate * 180.0 / kPi << ")d/s"
              << " ff="
              << ((rm_engaged && rf_out.solve.ok)
                      ? (rf_out.cmd_yaw - target_bearing) * 180.0 / kPi
                      : 0.0)
              << "deg"
              << " fire=" << fire_reason_name(
                                static_cast<FireOffReason>(g_fire_reason))
              << " shoot=" << command.shoot << "\n";
  }

  return command;
}
}  // namespace training
