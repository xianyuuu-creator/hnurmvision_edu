#pragma once
// CA/RM 双模型选择器（E029：只依据 RM 统一相位模型自身角速度切换）。
//   CA：平移 EKF（静止/平移共用同一滤波器，无独立"静止模型"，不估计
//       旋转角速度）；
//   RM：整车统一相位模型（旋转）。
// 转速单位：1 rpm = 2π/60 rad/s（kRpmToRadPerS）。
// 门限标定：训练靶 2.0 rad/s = 19.1 rpm。低于 kLowOmega（0.8 rad/s，
// ≈7.6 rpm）判平移/静止；高于 kHighOmega（1.2 rad/s，≈11.5 rpm）且 RM
// 可靠判旋转；过渡区保持当前模式（迟滞，临界转速不频繁切换）。
// 角速度来源：rotation::Model::omega()（RM 自身连续滤波状态）；EKF 不
// 参与旋转判定。本选择器按幅值 |ω| 判定（正反转同一口径）。
// rm_ready（旋转模型可做有界预测）是进入与保持 RM 的必要条件。
// 进入 RM 需连续 kEntryConfirmFrames 帧满足条件（角速度连续性确认，
// 单帧尖峰不触发切换）；退出保持：rm_ready 失效立即退 CA（模型过期），
// |ω| 低于 kLowOmega 迟滞退 CA；切换平滑由第五讲 Blender λ 与指令限速
// 承担，本选择器只做分支判定。
#include <cmath>

namespace training {
namespace model_selector {

constexpr double kPiSelector = 3.14159265358979323846;
constexpr double kRpmToRadPerS = 2.0 * kPiSelector / 60.0;

constexpr double kLowOmega = 0.8;   // rad/s（≈7.6 rpm），|ω| 低于 → CA
constexpr double kHighOmega = 1.2;  // rad/s（≈11.5 rpm），|ω| 高于 → RM（需可靠）
constexpr int kEntryConfirmFrames = 5;  // 进入 RM 需连续满足的帧数

enum class Mode { CA = 0, RM = 1 };

class Selector {
 public:
  // omega_rad_s: 锁定目标角速度（rad/s，带符号；内部按幅值判定）。
  // rm_ready: 旋转模型此刻是否可做有界预测（进入/保持 RM 的必要条件；
  //           rm_ready=false 时 omega 不参与判定，恒落 CA）。
  Mode update(double omega_rad_s, bool rm_ready) {
    const double abs_omega = std::abs(omega_rad_s);
    if (mode_ == Mode::CA) {
      if (rm_ready && abs_omega >= kHighOmega) {
        // 角速度连续性确认：连续 kEntryConfirmFrames 帧才进入 RM。
        if (++entry_confirm_ >= kEntryConfirmFrames) {
          mode_ = Mode::RM;
        }
      } else {
        entry_confirm_ = 0;
      }
    } else {
      if (!rm_ready || abs_omega <= kLowOmega) {
        mode_ = Mode::CA;
        entry_confirm_ = 0;
      }
    }
    return mode_;
  }

  Mode mode() const { return mode_; }
  void reset() {
    mode_ = Mode::CA;
    entry_confirm_ = 0;
  }

 private:
  Mode mode_ = Mode::CA;
  int entry_confirm_ = 0;
};

}  // namespace model_selector
}  // namespace training
