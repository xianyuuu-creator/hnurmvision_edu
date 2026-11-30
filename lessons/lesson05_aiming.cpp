#include "lessons.hpp"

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

// 静止目标的命令死区：PnP 位置有毫米级噪声，经过 yaw 后是 0.0x 度；
// 仿真器云台的命令死区只有 0.05°，所以偶尔会跟一下。目标确实静止时
// 保持上一帧命令，只有变化超过下面阈值才更新。
constexpr double kStaticSpeed = 0.05;    // m/s
constexpr double kStaticAccel = 0.3;     // m/s^2
constexpr double kStaticYawDeadband = 0.10 * kPi / 180.0;    // rad
constexpr double kStaticPitchDeadband = 0.08 * kPi / 180.0;  // rad
}  // namespace

Command lesson05_aiming(const Target& target, TimePoint timestamp,
                        double bullet_speed) {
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

  const bool continuous =
      last_call.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(now - last_call).count() < 0.2;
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

  // 3. 阶段三：目标在“图像年龄 + 云台/发弹延迟 + 弹丸飞行时间”内继续运动。
  //    先用直线距离猜飞行时间，再交替更新预测位置和飞行时间。
  //
  //    旋转靶（整车模式）：线性外推 p + vT 会把预测点甩到车体外，必须换成
  //    整车预测——车心平移 + 板绕车心旋转，选命中时刻最正对枪口的那块板：
  //      theta_fire = yaw + omega * lead_time
  //      p_aim = center + center_velocity * lead_time
  //              + radius * u(theta_fire + slot * 2π/N)
  const bool vehicle_mode = target.has_vehicle && target.plate_count > 0 &&
                            std::isfinite(target.yaw) &&
                            std::isfinite(target.omega) &&
                            std::isfinite(target.radius) && target.radius > 0.0;
  const Eigen::Vector3d center = target.center;
  // 枪口在车心系里的方向：板只有正对枪口才可见/可命中。
  const double phi_shoot = std::atan2(p_muzzle.y(), p_muzzle.x()) + kPi;
  const auto predict_aim = [&](double lead_time) -> Eigen::Vector3d {
    if (!vehicle_mode) {
      return p_muzzle + v_target * lead_time +
             0.5 * a_target * lead_time * lead_time;
    }
    const double theta_fire = target.yaw + target.omega * lead_time;
    const int slot = static_cast<int>(std::lround(
        std::remainder(phi_shoot - theta_fire, 2.0 * kPi) *
        target.plate_count / (2.0 * kPi)));
    const double phi_plate =
        theta_fire + slot * 2.0 * kPi / target.plate_count;
    const Eigen::Vector3d plate_dir(std::cos(phi_plate),
                                    std::sin(phi_plate), 0.0);
    return center + target.center_velocity * lead_time +
           target.radius * plate_dir;
  };

  double t_flight = p_muzzle.norm() / bullet_speed;
  Eigen::Vector3d p_aim = p_muzzle;
  double d = 0.0;
  double z = 0.0;
  double phi = 0.0;
  for (int i = 0; i < 3; ++i) {
    // 每次从原始 p_muzzle 重新算，避免把 v*t 重复累加。
    const double lead_time = age + t_flight + kExtraLeadTime;
    p_aim = predict_aim(lead_time);

    d = std::hypot(p_aim.x(), p_aim.y());
    z = p_aim.z();
    phi = std::atan2(z + 0.5 * kGravity * t_flight * t_flight, d);
    const double cos_phi = std::cos(phi);
    if (!(std::abs(cos_phi) > 1e-6)) return fail();
    t_flight = d / (bullet_speed * cos_phi);
  }

  // 用最终的 t_flight 再把 p_aim 对齐一次，保证 yaw 和 pitch 用同一个点。
  const double lead_time = age + t_flight + kExtraLeadTime;
  p_aim = predict_aim(lead_time);
  d = std::hypot(p_aim.x(), p_aim.y());
  z = p_aim.z();
  phi = std::atan2(z + 0.5 * kGravity * t_flight * t_flight, d);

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

  command.control = true;
  const bool stable = (++stable_frames >= kFireStableFrames);
  command.shoot = stable;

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
              << " shoot=" << command.shoot << "\n";
  }

  return command;
}
}  // namespace training
