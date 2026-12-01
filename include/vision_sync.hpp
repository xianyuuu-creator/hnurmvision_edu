#pragma once
// 图像与 IMU 姿态的时间同步（修复 C10 世界坐标漂移）。
//
// 根因：旧实现把"最新图像"和"最新 VisionRecvData"直接配对——两者回调独立，
// 时间戳相差 1~2 帧；云台以 ≤2.5 rad/s 转动时，0.066s 的错配在 3m 距离上
// 造成 ≈0.5m 的虚假世界坐标漂移（实测静止靶漂移 +0.49m）。
//
// 本文件提供纯逻辑（无 ROS 依赖，可离线测试）：
//   pose_from_yxz: 仿真器 YXZ 欧拉角（度，pitch 已按接口取负）→ 姿态四元数；
//   slerp: 最短路径球面线性插值（处理四元数双覆盖）；
//   match_pose: 在按时间有序的姿态历史中，按图像采集时刻取
//     精确匹配 / 括号 SLERP / 最近样本（受最大时间差约束）。
// 时间单位一律秒（double）。

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace training {
namespace vision_sync {

struct Sample {
  double t_s = 0.0;                    // 采集时刻（秒，与图像时间戳同一时钟）
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

// 仿真器接口的 YXZ 欧拉角 → 姿态四元数。
// 约定与 lesson02_io.cpp 原实现一致：yaw 绕 Y、pitch 绕 X、roll 绕 Z，
// 接口 pitch 方向与 Eigen 右手旋转相反（取负），组合顺序 Ry·Rx·Rz。
inline Eigen::Quaterniond pose_from_yxz(double yaw_rad, double pitch_rad,
                                        double roll_rad) {
  const Eigen::AngleAxisd yaw_rotation(yaw_rad, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd pitch_rotation(pitch_rad, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd roll_rotation(roll_rad, Eigen::Vector3d::UnitZ());
  Eigen::Quaterniond q(yaw_rotation * pitch_rotation * roll_rotation);
  q.normalize();
  return q;
}

// 最短路径球面线性插值。
inline Eigen::Quaterniond slerp(const Eigen::Quaterniond& a_in,
                                const Eigen::Quaterniond& b_in,
                                double alpha) {
  Eigen::Quaterniond a = a_in.normalized();
  Eigen::Quaterniond b = b_in.normalized();
  // 四元数双覆盖：q 与 -q 表示同一旋转，取点积为正的分支保证最短路径。
  double dot = a.coeffs().dot(b.coeffs());
  if (dot < 0.0) {
    b.coeffs() = -b.coeffs();
    dot = -dot;
  }
  const double clamped = std::clamp(dot, -1.0, 1.0);
  const double theta = std::acos(clamped);
  const double alpha_c = std::clamp(alpha, 0.0, 1.0);
  if (theta < 1e-9) return a;
  const double s0 = std::sin((1.0 - alpha_c) * theta) / std::sin(theta);
  const double s1 = std::sin(alpha_c * theta) / std::sin(theta);
  Eigen::Quaterniond q;
  q.coeffs() = s0 * a.coeffs() + s1 * b.coeffs();
  q.normalize();
  return q;
}

// 按图像采集时刻在（按 t_s 升序的）历史中匹配姿态。
//   1) 时间差 < 1e-9：精确命中，直接用；
//   2) 两侧有样本 t0 ≤ t_img ≤ t1：SLERP 插值；
//   3) 图像时刻在历史范围之外：取最近样本，但 |Δt| > max_age 视为无效
//      （禁止用过期姿态配当前图像）。
// 返回 false = 历史为空或全部过期。
// out_index（可选）返回所选用样本（或插值两侧中更近者）的下标，
// 供调用方取同一时刻的其他标量字段（如弹速）。
inline bool match_pose(const std::vector<Sample>& history_sorted,
                       double t_image, double max_age, Eigen::Quaterniond* out,
                       std::size_t* out_index = nullptr) {
  if (history_sorted.empty() || out == nullptr) return false;
  // 第一个 t_s > t_image 的位置。
  auto it = std::upper_bound(
      history_sorted.begin(), history_sorted.end(), t_image,
      [](double value, const Sample& s) { return value < s.t_s; });

  if (it == history_sorted.begin()) {
    // 图像早于最旧样本：用最旧样本，受 max_age 约束。
    const double dt = it->t_s - t_image;
    if (dt > max_age) return false;
    *out = it->q;
    if (out_index) *out_index = 0;
    return true;
  }
  if (it == history_sorted.end()) {
    // 图像晚于最新样本：用最新样本，受 max_age 约束。
    const Sample& last = history_sorted.back();
    const double dt = t_image - last.t_s;
    if (dt > max_age) return false;
    *out = last.q;
    if (out_index) *out_index = history_sorted.size() - 1;
    return true;
  }
  const Sample& s1 = *it;
  const Sample& s0 = *(it - 1);
  const std::size_t i0 = static_cast<std::size_t>(it - 1 - history_sorted.begin());
  const std::size_t i1 = i0 + 1;
  const double dt = s1.t_s - s0.t_s;
  if (t_image - s0.t_s < 1e-9) {
    *out = s0.q;
    if (out_index) *out_index = i0;
    return true;
  }
  if (!(dt > 0.0)) {  // 重复时间戳
    *out = s0.q;
    if (out_index) *out_index = i0;
    return true;
  }
  *out = slerp(s0.q, s1.q, (t_image - s0.t_s) / dt);
  if (out_index) {
    *out_index = (t_image - s0.t_s <= s1.t_s - t_image) ? i0 : i1;
  }
  return true;
}

}  // namespace vision_sync
}  // namespace training
