#pragma once
// 第十二轮：预测架构拆分——模型选择器。
//
// 按整车角速度自动选择预测分支：
//   CA 分支：单装甲板 CA 运动模型（静止/平移），原样保留。
//   RM 分支：整车运动模型（Vehicle EKF 证据 + 统一车辆相位 RotationModel）。
// 两套模型独立维护状态（lesson04 中 CA 的卡尔曼状态与整车滤波器/旋转模型
// 是分离对象，互不写入）；选择器只决定"本帧输出走哪条分支"。
//
// 转速单位统一：rad/s ↔ rpm，1 rpm = 2π/60 rad/s（kRpmToRadPerS）。
// 用户参考门限 20/30 rpm（= 2.09/3.14 rad/s）高于训练靶转速 2.0 rad/s
// （= 19.1 rpm）——直用参考值旋转靶将永远留在 CA 分支。按训练场景标定：
// 低于 kLowOmega（0.8 rad/s ≈ 7.6 rpm）→ CA；高于 kHighOmega
// （1.2 rad/s ≈ 11.5 rpm）且 RM 可靠 → RM；过渡区保持当前模式（迟滞），
// 临界转速附近不频繁切换。真实考核靶转速若在 20~30 rpm，把两个常量改回
// 20/30 rpm 的 rad/s 值（kRpmToRadPerS × rpm）即可，结构不变。
//
// RM 可靠性（rm_ready = 旋转模型此刻可做有界预测）是进入**与保持** RM 的
// 必要条件：状态不可靠时立即退回 CA，禁止让错误的整车状态持续控制云台
// （丢失目标后 ≤ 有界外推有效期自动退出旋转预测）。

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
  // omega_rad_s: 当前整车角速度估计（RM 有效时用 RM 的 ω——位置角回归
  //              无偏差；否则用 Vehicle EKF 的 ω 作过渡期估计）。
  // rm_ready: 旋转模型此刻是否可做有界预测（进入/保持 RM 的必要条件）。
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
