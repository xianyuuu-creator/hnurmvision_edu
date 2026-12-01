#include "lessons.hpp"
#include "hit_solver.hpp"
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
// 第五讲：弹道解算
//
// 输入格式：
//   target       : const Target&；position 单位 m，velocity 单位 m/s，二者均采用
//                  第四讲规定的 x 向前、y 向左、z 向上坐标系。
//   timestamp    : TimePoint，target 对应的图像时刻，用于计算预测时间。
//   bullet_speed : double，弹丸初速度，单位 m/s，必须为有限正数。
// 输出格式：
//   Command：
//   - control : true 表示请求云台跟随；无法产生安全解时必须为 false；
//   - shoot   : true 表示请求发射，最终仍受 IO 层 allow_fire 和有效性门控；
//   - yaw     : 世界/IMU 参考系下的绝对偏航角，单位 rad；
//   - pitch   : 世界/IMU 参考系下的绝对俯仰角，单位 rad。
// 验收：仿真器完成静止靶、平移靶任务。

namespace {
// 25° 是云台安装仰角：枪口实际仰角 = Command.pitch + 25°。
constexpr double kMountPitch = 25.0 * kPi / 180.0;  // rad

// 仿真器云台 YXZ 欧拉角的零位朝向是模型 -Z，对应讲义世界系的 +y（左侧 90°）。
// 讲义世界系的 yaw 从云台初始朝向（世界 +x）量起，所以命令角要减去 90°。
// 验证：静止靶 bearing≈0°，启动时 VisionRecvData.yaw≈-90°，两者一致。
constexpr double kYawFrameOffset = -kPi / 2.0;  // rad

// 仿真器的真空抛物线：没有气动阻力。
constexpr double kGravity = 9.81;  // m/s^2

// 仿真器射速会在 6.0~6.5 发/秒之间波动；0.07 是 88% 那一轮的设置，
// 0.09 实测没有变好（端点过冲反而更明显），回退到 0.07。
constexpr double kExtraLeadTime = 0.07;  // s

// 阶段四门控。
constexpr double kMinRange = 0.3;        // m
constexpr double kMaxRange = 15.0;       // m
constexpr double kMaxPitch = 0.785;      // rad，云台 ±45°
constexpr double kMaxTrackSpeed = 1.2;   // m/s，训练场景目标速度上限，防跟踪尖峰
constexpr double kMaxTrackAccel = 3.0;   // m/s^2，加速度异常时认为跟踪不可信
constexpr int kFireStableFrames = 3;     // 连续有效帧后才允许开火

// ---------------- 第十轮：射击状态与观测状态分离 ----------------
// 开火不要求每帧都有新检测：模型可信、预测命中条件有效即可连续输出
// 射击请求。RM 路径的额外门控：
//   kMaxFireAimSigma = 0.05 m：命中点预测不确定度上限（板高 60 mm，
//     ±30 mm 命中容差，1σ 门留裕量）；
//   云台对准门：云台还在大幅运动（接管切换/甩飞恢复）时不开火，
//   允许误差按"跟踪滞后 ≈ 指令速率 × 云台伺服滞后"估算
//   （0.5 rad/s × 0.15 s ≈ 0.075 rad < 0.10 rad）。
constexpr double kMaxFireAimSigma = 0.05;                 // m
constexpr double kFireGimbalYawTol = 0.10;                // rad
constexpr double kFireGimbalPitchTol = 0.06;              // rad

// 静止目标的命令死区：PnP 位置有毫米级噪声，经过 yaw 后是 0.0x 度；
// 仿真器云台的命令死区只有 0.05°，所以偶尔会跟一下。目标确实静止时
// 保持上一帧命令，只有变化超过下面阈值才更新。
constexpr double kStaticSpeed = 0.05;    // m/s
constexpr double kStaticAccel = 0.3;     // m/s^2
constexpr double kStaticYawDeadband = 0.10 * kPi / 180.0;    // rad
constexpr double kStaticPitchDeadband = 0.08 * kPi / 180.0;  // rad

// ---------------- 第八轮：抽动事件日志 ----------------
// 环形缓冲 64 帧，记录控制链路的 8 层数据；相邻帧"发送指令"|Δyaw| 或
// |Δpitch| > kTwitchThreshold（3°，正常指令速率 ≤0.5rad/s×33ms≈0.016rad，
// 3° ≈ 3 倍裕量）时，把触发前后各 20 帧导出到 /tmp/hnurm_diag/event_*.csv。
// 每帧字段：t_s, fresh, trust, lambda, rm_valid, rm_residual, rm_omega,
// rm_theta, aim_ca(3), aim_rm(3), aim_fused(3), pre_yaw, pre_pitch,
// post_yaw, post_pitch, gim_yaw, gim_pitch。
constexpr double kTwitchThreshold = 3.0 * kPi / 180.0;  // rad
constexpr double kTwitchCooldown = 1.0;                 // s，两次导出最小间隔

struct TwitchEventLog {
  struct Frame {
    double t_s = 0, fresh = 0, trust = 0, lambda = 0, rm_valid = 0;
    double rm_residual = 0, rm_omega = 0, rm_theta = 0;
    double ca_x = 0, ca_y = 0, ca_z = 0, rm_x = 0, rm_y = 0, rm_z = 0;
    double aim_x = 0, aim_y = 0, aim_z = 0;
    double pre_yaw = 0, pre_pitch = 0, post_yaw = 0, post_pitch = 0;
    double gim_yaw = 0, gim_pitch = 0;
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
    out << "t_s,fresh,trust,lambda,rm_valid,rm_residual,rm_omega,rm_theta,"
           "ca_x,ca_y,ca_z,rm_x,rm_y,rm_z,aim_x,aim_y,aim_z,"
           "pre_yaw,pre_pitch,post_yaw,post_pitch,gim_yaw,gim_pitch\n";
    out << std::fixed << std::setprecision(6);
    for (const Frame& f : ring) {
      out << f.t_s << ',' << f.fresh << ',' << f.trust << ',' << f.lambda << ','
          << f.rm_valid << ',' << f.rm_residual << ',' << f.rm_omega << ','
          << f.rm_theta << ',' << f.ca_x << ',' << f.ca_y << ',' << f.ca_z
          << ',' << f.rm_x << ',' << f.rm_y << ',' << f.rm_z << ',' << f.aim_x
          << ',' << f.aim_y << ',' << f.aim_z << ',' << f.pre_yaw << ','
          << f.pre_pitch << ',' << f.post_yaw << ',' << f.post_pitch << ','
          << f.gim_yaw << ',' << f.gim_pitch << '\n';
    }
    for (const Frame& f : pending) {
      out << f.t_s << ',' << f.fresh << ',' << f.trust << ',' << f.lambda << ','
          << f.rm_valid << ',' << f.rm_residual << ',' << f.rm_omega << ','
          << f.rm_theta << ',' << f.ca_x << ',' << f.ca_y << ',' << f.ca_z
          << ',' << f.rm_x << ',' << f.rm_y << ',' << f.rm_z << ',' << f.aim_x
          << ',' << f.aim_y << ',' << f.aim_z << ',' << f.pre_yaw << ','
          << f.pre_pitch << ',' << f.post_yaw << ',' << f.post_pitch << ','
          << f.gim_yaw << ',' << f.gim_pitch << '\n';
    }
    std::cout << "[twitch] event dumped: " << path << "\n";
  }
};

TwitchEventLog& twitch_log() {
  static TwitchEventLog log;
  return log;
}
}  // namespace

Command lesson05_aiming(const Target& target, TimePoint timestamp,
                        double bullet_speed, double gimbal_yaw_rad,
                        double gimbal_pitch_rad) {
  // 连续有效帧：目标丢失/时间跳变后重新计数，避免刚锁定或刚换靶就开火。
  static int stable_frames = 0;
  static TimePoint last_call{};
  static bool has_last_command = false;
  static double last_yaw = 0.0;
  static double last_pitch = 0.0;
  // 软失败：当帧不给云台/开火指令，但**不**打断 stable_frames 连续计数。
  // 门控失败大多是单帧尖峰（距离/俯仰/速度边界），下一帧就会恢复；
  // 重置计数会让每个尖峰都再禁射 3 帧，实测平移靶因此少发约 1/4 的弹。
  // 真正的"重新锁定"由第四讲丢失重置 + 下面的 continuous 判定负责。
  const auto fail = []() {
    has_last_command = false;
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

  // 第四讲的 Target 相对云台原点；子弹从枪口发射。枪口在云台系里约
  // 前 1.1 cm、上 11.0 cm。这里先用世界系常量近似，不做旋转修正。
  const Eigen::Vector3d muzzle_offset(0.011, 0.0, 0.110);
  const Eigen::Vector3d p_muzzle = target.position - muzzle_offset;
  const Eigen::Vector3d v_target = target.velocity;
  const Eigen::Vector3d a_target = target.acceleration;

  // 2. 距离门控（先用枪口到当前目标的水平距离粗筛）。
  const double d0 = std::hypot(p_muzzle.x(), p_muzzle.y());
  if (d0 < kMinRange || d0 > kMaxRange) return fail();

  // 3. 阶段三：目标在“图像年龄 + 管道延迟 + 弹丸飞行时间”内继续运动。
  //    线性模式（静止/平移）：p + v·T + ½a·T²，3 次定点迭代
  //    （收敛因子 ≈ |v|/v₀ ≪ 1），每次从原始 p_muzzle 重算避免 v·t 重复累加。
  //    整车模式（第三轮）：弹道与旋转运动联立解算（hit_solver.hpp），
  //    直接解不动点 t* = g(P_target(t*), v₀)，一次给出命中点与仰角；
  //    预测时刻 = 图像时刻 + age + kExtraLeadTime + t_flight = 弹丸实际抵达时刻，
  //    固定提前量只作管道延迟估计，不与飞行时间混用。
  const bool vehicle_mode = target.has_vehicle && target.plate_count > 0 &&
                            std::isfinite(target.yaw) &&
                            std::isfinite(target.omega) &&
                            std::isfinite(target.radius) && target.radius > 0.0;
  // 3a. 线性（CA）命中点：p + v·T + ½a·T²，3 次定点迭代（收敛因子 |v|/v₀ ≪ 1）。
  //     静止/平移靶的完整原有路径。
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
  // 3b. 旋转模型（RM）命中点：弹道与旋转运动联立解算（hit_solver）。
  //     第十轮：解算内按统一车辆相位（θ+ω·Δt+½α·Δt²）逐板评估命中时刻
  //     位置/法线/射线-板面交点/入射角，选"实际可命中"的最正对板；
  //     同时输出命中点不确定度 aim_sigma（射击门控用）。
  Eigen::Vector3d aim_rm = aim_ca;
  hit_solver::Result solved;
  // 命中板身份锁定（第十一轮）：跨帧持久；相邻帧不得在两个都可命中的
  // 板之间无理由横跳，切换必须有明确几何依据（锁定板不可命中或候选板
  // 连续多帧明显更优）。
  static hit_solver::PlateLock rm_plate_lock;
  if (vehicle_mode) {
    hit_solver::Input solve_in;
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
    solved = hit_solver::solve(solve_in, &rm_plate_lock);
    if (solved.ok) aim_rm = solved.aim_point;
  }
  // 3c. 输出选择（第九/十轮）：不再对可能属于不同板的命中点做三维融合
  //     （融合会产生不存在的虚拟瞄准点）。λ 仍连续爬升/衰减作为证据度量，
  //     但输出是单模型真实板命中点：λ≥0.7 切入 RM、<0.3 切回 CA（迟滞防抖），
  //     切换由输出限速器在控制层平滑。第十轮：接管证据以"统一车辆模型的
  //     预测能力"为主（rm_valid + rm_predict_ok + 几何稳定 + CA/RM 一致），
  //     不再要求逐帧新观测；从零重新接管仍需真实观测锚定。
  static takeover::Blender blender;
  const double ca_rm_dist =
      vehicle_mode && solved.ok ? (aim_rm - aim_ca).norm() : 0.0;
  const double lambda = blender.update(
      dt_frame, target.rm_valid, target.rm_predict_ok, target.center,
      target.omega, target.rm_residual, ca_rm_dist, target.fresh_observation);
  static bool rm_engaged = false;
  rm_engaged = vehicle_mode &&
               ((rm_engaged && lambda >= 0.3) || (!rm_engaged && lambda >= 0.7));
  Eigen::Vector3d p_aim = aim_ca;
  // 第十轮：RM 接管时，俯仰角/飞行时间必须用 RM 弹道解算的同一结果——
  // 旧版用 CA 路径迭代出的 t_flight 配 RM 命中点，弹道俯仰不一致，
  // 旋转靶在垂直方向系统性偏弹。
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

  // 4. 可达性与距离门控：判别式 < 0 表示这个弹速够不到。
  const double v2 = bullet_speed * bullet_speed;
  const double discriminant =
      v2 * v2 - kGravity * (kGravity * d * d + 2.0 * z * v2);
  if (!(discriminant >= 0.0)) return fail();
  if (!std::isfinite(t_flight) || !(t_flight > 0.0)) return fail();
  if (d < kMinRange || d > kMaxRange) return fail();

  // 5. 输出角与限幅。
  Command command;
  const double target_bearing = std::atan2(p_aim.y(), p_aim.x());
  command.yaw = target_bearing + kYawFrameOffset;
  command.pitch = phi - kMountPitch;
  if (!std::isfinite(command.yaw) || !std::isfinite(command.pitch)) {
    return fail();
  }
  if (std::abs(command.pitch) > kMaxPitch) return fail();

  // 6. 速度/加速度尖峰门控：挡住跟踪器的坏状态。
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

  // 8. 最终指令限速（第六轮建立）：任何模型切换/预测跳变不得产生瞬时大幅转向。
  //    RM 接管时锚定实际云台反馈角（第十轮，防限速器内部状态与云台实际
  //    位置脱节造成追摆）；CA/静止/平移路径保持第九轮行为（上一帧限幅
  //    输出锚定）——反馈锚定会改变平移路径的命令动态，实测平移 DPS 回退，
  //    故非 RM 路径不启用（用户要求回退平移路径到 DPS≈80 阶段）。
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
  // 射击状态与观测状态分离（第十轮）只在 RM 接管路径启用：RM 路径允许
  // 模型可信时无检测帧连续开火，同时按命中条件（可命中性/不确定度/预测
  // 有效期）与云台对准门控。CA（静止/平移）路径保持第九轮行为
  // （shoot = stable 连续帧门）——第十轮的云台对准门会切掉平移靶高速段
  // 的射击，实测平移 DPS 回退，故不在 CA 路径启用。
  bool shoot = stable;
  if (rm_engaged) {
    shoot = shoot && solved.ok && solved.feasible &&
            solved.aim_sigma <= kMaxFireAimSigma &&
            target.rm_predict_ok;
    // 云台对准门：云台尚未接近目标时不开火（接管切换/大幅机动期间）。
    if (shoot && std::isfinite(gimbal_yaw_rad) &&
        std::isfinite(gimbal_pitch_rad)) {
      const double gim_err_yaw =
          std::abs(takeover::wrap_pi(command.yaw - gimbal_yaw_rad));
      const double gim_err_pitch = std::abs(command.pitch - gimbal_pitch_rad);
      shoot = gim_err_yaw <= kFireGimbalYawTol &&
              gim_err_pitch <= kFireGimbalPitchTol;
    }
  }
  command.shoot = shoot;

  // 8.5 抽动事件记录（第八轮）：限速后逐帧入环，触发时导出前后各 20 帧。
  {
    TwitchEventLog::Frame fr;
    fr.t_s = twitch_log().t_of(timestamp);
    fr.fresh = target.fresh_observation ? 1.0 : 0.0;
    fr.trust = target.vehicle_trust;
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
              << " shoot=" << command.shoot << "\n";
  }

  return command;
}
}  // namespace training
