#pragma once
// 第六轮建立、第十轮重构：CA ↔ RotationModel 接管与最终指令限速。
//
// 第十轮原则：
//   1) 接管证据以"统一车辆模型的预测能力"为主：RM 几何有效（残差门）+
//      有界预测仍有效（rm_predict_ok，含不确定度决定的外推有效期）+
//      几何状态时间稳定（圆心/ω 无跳变）+ CA/RM 命中点一致性（弱门）。
//      不再把"本帧是否新观测"作为持续证据（稀疏检测下会使 λ 反复衰减，
//      控制目标在 CA/RM 间来回拉扯）——新鲜度只用于"从零重新接管"的锚定。
//   2) 两个模型命中点可能属于不同板，禁止三维线性融合出虚拟瞄准点。
//      λ 仍连续爬升/衰减作为证据度量，输出由 lesson05 的迟滞开关
//      （λ≥0.7 切入 RM、<0.3 切回 CA）选择单一模型真实板命中点。
//   3) 最终指令限速锚定**实际云台反馈角**（与命令同参考系），不再用
//      限速器自己的历史输出做锚——历史输出与云台实际位置脱节时，限速器
//      会把云台推向错误方向（"限速器与实际反馈角不一致"→追摆/甩飞根因）。
//      反馈不可用时退回上一帧限幅输出。
//
// 参数推导（第六轮，数值不变）：
//   kRampUp = 1.25/s：RM 预热（≈0.5s）+ 满权重爬升（0.8s）合计 ≈1.3s，
//     满足考核 2 秒重锁预算；kRampDown = 4.0/s：失效后 0.25s 内退出（fail fast）。
//   kMaxCenterDrift = 0.05 m：圆心估计误差 ~3mm 级，5cm 阻断突变而非噪声；
//   kMaxOmegaJump = 0.5 rad/s：真实 ω 恒定，单帧跳 0.5 必为错误段/假数据；
//   kMaxCaRmDist = 0.5 m：真旋转靶上 CA 线性预测与 RM 命中点差 ≈9cm，
//     0.5m 只阻断灾难性 RM 状态。
//   限速：kMaxCmdYawRate=3.0、kMaxCmdPitchRate=2.0 rad/s（第六轮推导，
//     云台自身限速 2.5 rad/s，正常跟踪指令速率 ≤0.5 rad/s）。

#include "types.hpp"

#include <chrono>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace takeover {

constexpr double kRampUp = 1.25;          // 1/s
constexpr double kRampDown = 4.0;         // 1/s
constexpr double kMaxResidual = 0.025;    // m，与 RotationModel 同门
constexpr double kMaxCenterDrift = 0.05;  // m
constexpr double kMaxOmegaJump = 0.5;     // rad/s
constexpr double kMaxCaRmDist = 0.5;      // m
// 第十轮：λ 低于该值时视为"未接管"，重新爬升需要真实新观测锚定
// （旧 λ/旧 RM 相位不得直接参与新的接管）。
constexpr double kBootstrapLambda = 0.05;

// 最终指令限速：|Δyaw|/帧 ≤ kMaxCmdYawRate·dt、|Δpitch|/帧 ≤ kMaxCmdPitchRate·dt。
// 角度差用最短圆周差（wrap 到 ±π）。
constexpr double kMaxCmdYawRate = 3.0;    // rad/s
constexpr double kMaxCmdPitchRate = 2.0;  // rad/s

inline double wrap_pi(double angle) {
  return std::remainder(angle, 2.0 * kPi);
}

// 对最终输出角度做速率限幅（纯函数，可离线测试）。
// 第十轮：锚 = 实际云台反馈角（feedback_yaw/pitch，与命令同参考系），
// 反馈不可用（has_feedback=false 或非有限）时退回上一帧限幅输出。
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
  // dt_s：距上次调用的秒数；其余见文件头。返回更新后的 λ。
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
      return false;  // 首帧无参照，不直接给证据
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
