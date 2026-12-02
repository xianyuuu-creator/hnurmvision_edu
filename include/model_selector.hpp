#pragma once
// CA/RM 双模型选择器：按整车角速度自动选择预测分支。
//   CA：单板 CA 运动模型（静止/平移）；RM：整车运动模型（旋转）。
// 转速单位：1 rpm = 2π/60 rad/s（kRpmToRadPerS）。
// 门限标定：训练靶 2.0 rad/s = 19.1 rpm。低于 kLowOmega（0.8 rad/s，
// ≈7.6 rpm）判平移/静止；高于 kHighOmega（1.2 rad/s，≈11.5 rpm）且 RM
// 可靠判旋转；过渡区保持当前模式（迟滞，临界转速不频繁切换）。若目标
// 转速按 20/30 rpm 设计，把两个常量改回 kRpmToRadPerS×20/30 即可。
// rm_ready（旋转模型可做有界预测）是进入与保持 RM 的必要条件。
#include <cmath>

namespace training {
namespace model_selector {

constexpr double kPiSelector = 3.14159265358979323846;
constexpr double kRpmToRadPerS = 2.0 * kPiSelector / 60.0;

constexpr double kLowOmega = 0.8;   // rad/s（≈7.6 rpm），低于 → CA
constexpr double kHighOmega = 1.2;  // rad/s（≈11.5 rpm），高于 → RM（需可靠）

enum class Mode { CA = 0, RM = 1 };

class Selector {
 public:
  // omega_rad_s: 旋转模型估计的整车角速度（rotation::Model::omega()）。
  // rm_ready: 旋转模型此刻是否可做有界预测（进入/保持 RM 的必要条件；
  //           rm_ready=false 时 omega 不参与判定，恒落 CA）。
  Mode update(double omega_rad_s, bool rm_ready) {
    if (mode_ == Mode::CA) {
      if (rm_ready && omega_rad_s >= kHighOmega) {
        mode_ = Mode::RM;
      }
    } else {
      if (!rm_ready || omega_rad_s <= kLowOmega) {
        mode_ = Mode::CA;
      }
    }
    return mode_;
  }

  Mode mode() const { return mode_; }
  void reset() { mode_ = Mode::CA; }

 private:
  Mode mode_ = Mode::CA;
};

}  // namespace model_selector
}  // namespace training
