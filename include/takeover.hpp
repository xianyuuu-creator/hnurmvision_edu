#pragma once
// CA ↔ RM 接管（Blender）与最终指令限速。
//
// 接管证据以旋转模型的预测能力为主：rm_valid + rm_predict_ok + 残差门 +
// 几何稳定（圆心/ω 无跳变）+ CA/RM 命中点一致性（弱门）。两个模型的
// 命中点可能属于不同板，禁止三维融合——λ 只作证据度量，输出由调用方
// 按 λ 迟滞切换单一模型的命中点。从零重新接管（λ≈0）需真实观测锚定。
// λ 爬升 kRampUp/kRampDown（约 1.3 s 满权重 / 0.25 s 退出，考核重锁预算内）。
//
// 限速器把最终指令相对锚点限幅（yaw ≤3.0 rad/s、pitch ≤2.0 rad/s，
// 角度差取最短圆周差）。锚点可用实际云台反馈角（RM 接管路径，防限速器
// 内部状态与云台实际位置脱节）或上一帧限幅输出（CA 路径）。
//
#include "types.hpp"

#include <chrono>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace takeover {

constexpr double kRampUp = 1.25;          // 1/s
constexpr double kRampDown = 4.0;         // 1/s
constexpr double kMaxResidual = 0.025;    // m，与 RotationModel 同门
constexpr double kMaxCenterDrift = 0.05;  // m，圆心估计误差 ~3mm，5cm 只断突变
constexpr double kMaxOmegaJump = 0.5;     // rad/s，真实 ω 恒定，单帧跳 0.5 必为坏数据
constexpr double kMaxCaRmDist = 0.5;      // m，只阻断灾难性 RM 状态
// λ 低于该值视为未接管，重新爬升需真实新观测锚定。
constexpr double kBootstrapLambda = 0.05;

// 指令限速上限（正常跟踪 ≤0.5 rad/s，只阻断病态跳变）。
constexpr double kMaxCmdYawRate = 3.0;    // rad/s
constexpr double kMaxCmdPitchRate = 2.0;  // rad/s

inline double wrap_pi(double angle) {
  return std::remainder(angle, 2.0 * kPi);
}

// 对最终输出角度做速率限幅（纯函数）。锚 = 云台反馈角（与命令同参考
// 系），反馈不可用时退回上一帧限幅输出。
inline void limit_command_rate(double dt_s, double* yaw, double* pitch,
                               double feedback_yaw, double feedback_pitch,
                               bool has_feedback, double* last_yaw,
                               double* last_pitch) {
  if (!(dt_s > 0.0) || yaw == nullptr || pitch == nullptr ||
      last_yaw == nullptr || last_pitch == nullptr) {
    return;
  }
  const bool use_feedback =
      has_feedback && std::isfinite(feedback_yaw) &&
      std::isfinite(feedback_pitch);
  const double anchor_yaw = use_feedback ? feedback_yaw : *last_yaw;
  const double anchor_pitch = use_feedback ? feedback_pitch : *last_pitch;
  const double max_dyaw = kMaxCmdYawRate * dt_s;
  const double max_dpitch = kMaxCmdPitchRate * dt_s;
  double dyaw = wrap_pi(*yaw - anchor_yaw);
  double dpitch = *pitch - anchor_pitch;
  dyaw = std::clamp(dyaw, -max_dyaw, max_dyaw);
  dpitch = std::clamp(dpitch, -max_dpitch, max_dpitch);
  *yaw = wrap_pi(anchor_yaw + dyaw);
  *pitch = anchor_pitch + dpitch;
  *last_yaw = *yaw;
  *last_pitch = *pitch;
}

class Blender {
 public:
  // 返回更新后的 λ。
  double update(double dt_s, bool rm_valid, bool rm_predict_ok,
                const Eigen::Vector3d& rm_center, double rm_omega,
                double rm_residual, double ca_rm_dist, bool has_fresh_obs) {
    const bool evidence_ok =
        rm_valid && rm_predict_ok && rm_residual <= kMaxResidual &&
        std::isfinite(rm_omega) && std::isfinite(rm_residual) &&
        std::isfinite(ca_rm_dist) && ca_rm_dist <= kMaxCaRmDist &&
        stable_geometry(rm_center, rm_omega) &&
        // 从零重新接管必须由真实新观测锚定；接管中不要求逐帧新鲜
        //（模型预测能力本身已限定观测过期上限）。
        (lambda_ >= kBootstrapLambda || has_fresh_obs);

    const double rate = evidence_ok ? kRampUp : kRampDown;
    lambda_ = evidence_ok
                  ? std::min(1.0, lambda_ + rate * std::max(dt_s, 0.0))
                  : std::max(0.0, lambda_ - rate * std::max(dt_s, 0.0));
    return lambda_;
  }

  double lambda() const { return lambda_; }

  void reset() {
    lambda_ = 0.0;
    has_last_ = false;
    last_center_.setZero();
    last_omega_ = 0.0;
  }

 private:
  bool stable_geometry(const Eigen::Vector3d& center, double omega) {
    if (!has_last_) {
      last_center_ = center;
      last_omega_ = omega;
      has_last_ = true;
      return false;  // 首帧无参照
    }
    const bool ok = (center - last_center_).norm() <= kMaxCenterDrift &&
                    std::abs(omega - last_omega_) <= kMaxOmegaJump;
    last_center_ = center;
    last_omega_ = omega;
    return ok;
  }

  double lambda_ = 0.0;
  bool has_last_ = false;
  Eigen::Vector3d last_center_ = Eigen::Vector3d::Zero();
  double last_omega_ = 0.0;
};

}  // namespace takeover
}  // namespace training
