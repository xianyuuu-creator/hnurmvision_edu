#pragma once
// CA/RM 双模型选择器：按整车角速度自动选择预测分支。
//   CA：单板 CA 运动模型（静止/平移）；RM：整车运动模型（旋转）。
// 转速单位：1 rpm = 2π/60 rad/s（kRpmToRadPerS）。
// 门限标定：训练靶 2.0 rad/s = 19.1 rpm。低于 kLowOmega（0.8 rad/s，
// ≈7.6 rpm）判平移/静止；高于 kHighOmega（1.2 rad/s，≈11.5 rpm）且 RM
// 可靠判旋转；过渡区保持当前模式（迟滞，临界转速不频繁切换）。若目标
// 转速按 20/30 rpm 设计，把两个常量改回 kRpmToRadPerS×20/30 即可。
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

constexpr double kLowOmega = 0.8;   // rad/s（≈7.6 rpm），低于 → CA
constexpr double kHighOmega = 1.2;  // rad/s（≈11.5 rpm），高于 → RM（需可靠）
constexpr int kEntryConfirmFrames = 5;  // 进入 RM 需连续满足的帧数
constexpr int kExitConfirmFrames = 5;   // 退出 RM 需连续不满足的帧数（退出
                                        // 持续性判断：与进入确认对称）

enum class Mode { CA = 0, RM = 1 };

class Selector {
 public:
  // omega_rad_s: 旋转模型估计的整车角速度（rotation::Model::omega()）。
  // rm_ready: 旋转模型此刻是否可做有界预测（进入/保持 RM 的必要条件；
  //           rm_ready=false 时 omega 不参与判定，恒落 CA）。
  Mode update(double omega_rad_s, bool rm_ready) {
    if (mode_ == Mode::CA) {
      if (rm_ready && omega_rad_s >= kHighOmega) {
        // 角速度连续性确认：连续 kEntryConfirmFrames 帧才进入 RM。
        if (++entry_confirm_ >= kEntryConfirmFrames) {
          mode_ = Mode::RM;
          exit_confirm_ = 0;
        }
      } else {
        entry_confirm_ = 0;
      }
    } else {
      if (!rm_ready || omega_rad_s <= kLowOmega) {
        // 退出持续性判断：预测短暂过期（短时漏检把 TRACKING 外推打穿）
        // /单帧 ω 估计异常不立即降级 CA——确认窗口内 rm_ready 恢复即
        // 无缝继续，不触发重新 5 帧进入确认与 Blender λ 爬坡（对应
        // "偶尔突然停火→一段时间后自动恢复"）。真正换目标/长期失联时
        // 条件持续成立，仍正常退出（多等 kExitConfirmFrames 帧，无损
        // 害：等待期输出已回退 CA/保持路径）。
        if (++exit_confirm_ >= kExitConfirmFrames) {
          mode_ = Mode::CA;
          entry_confirm_ = 0;
          exit_confirm_ = 0;
        }
      } else {
        exit_confirm_ = 0;
      }
    }
    return mode_;
  }

  Mode mode() const { return mode_; }
  void reset() {
    mode_ = Mode::CA;
    entry_confirm_ = 0;
    exit_confirm_ = 0;
  }

 private:
  Mode mode_ = Mode::CA;
  int entry_confirm_ = 0;
  int exit_confirm_ = 0;
};

}  // namespace model_selector
}  // namespace training
