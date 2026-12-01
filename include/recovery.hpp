#pragma once
// 第二轮算法修改：目标丢失恢复状态机（纯逻辑，无 ROS/无 IO 依赖，可离线测试）。
//
// 职责：lesson04 无目标输出时，接管"发给云台的指令"这一件事——
//   短暂丢失保持最后可信指向（防止仿真器云台冻结），
//   长时间丢失做有界、低速、可中止的 yaw 搜索，
//   重新检测后经连续确认才回到跟踪。
//
// 与正常跟踪的边界（在 main.cpp 里保证）：有目标 → 正常 lesson05 指令，
// recovery 只记录可信指向；无目标 → 本状态机输出指令。两者互斥，
// 不存在两个模块同时写云台。
//
// 控制接口事实（lesson02_io.cpp:86-116 + 仿真器 plugin.rs:421-462）：
//   - 指令是绝对角度（yaw 无机械/软件限位；pitch 由仿真器钳制在 ±0.785 rad，
//     lesson05 的 |pitch|≤45° 门与之一致，因此沿用最后可信 pitch 必然安全）；
//   - control=true 且 shoot=false → 仿真器只转云台不开火（CONVERGING）；
//   - 云台以 ≤2.5 rad/s 逼近指令角，搜索扫速必须低于它。
//
// 参数推导：
//   kLostGrace = 0.5 s：与 lesson04 的 kMaxDt（"跟踪断掉"）同一语义，
//     短于它的丢失按短暂遮挡处理，保持最后可信指向等待重捕；
//   kSearchAmp = 0.3 rad（≈17°）：目标在丢失期间的位置变化上界——
//     训练靶最快 0.79 m/s（平移幅度 0.5 m / 周期 4 s 的峰值速度），
//     失联约 1 s 位移 ≤0.8 m，3 m 处方位变化 ≤ atan(0.8/3) ≈ 0.26 rad，取 0.3；
//   kSearchPeriod = 4.0 s：仿真器平移周期（已知场景时间尺度），
//     一个周期扫完一个完整往返；峰值扫速 = amp·2π/P ≈ 0.47 rad/s，
//     远低于云台 2.5 rad/s 限速，且 26fps 下每帧仅 ~0.018 rad，检测来得及响应；
//   kSearchTimeout = 10.0 s：2.5 个完整扫描周期仍未找回 → 安全退化到 HOLD；
//   kReacquireFrames = 3：与 lesson05 kFireStableFrames 同语义（连续 3 帧才可信）。
#include "types.hpp"

#include <chrono>
#include <cmath>

namespace training {
namespace recovery {

constexpr double kLostGrace = 0.5;     // s
constexpr double kSearchAmp = 0.3;     // rad
constexpr double kSearchPeriod = 4.0;  // s
constexpr double kSearchTimeout = 10.0;  // s
constexpr int kReacquireFrames = 3;

enum class Mode {
  TRACKING,   // 有目标，正常跟踪（recovery 不输出指令）
  LOST,       // 短暂丢失：保持最后可信指向
  SEARCH,     // 长时间丢失：绕最后可信指向做有界正弦扫描
  REACQUIRE,  // 重新检测到目标：连续确认中（指令由正常跟踪路径给出）
  HOLD,       // 搜索超时后的安全退化：被动保持最后可信指向
};

struct SearchCommand {
  bool control = false;    // 是否请求云台控制
  double yaw_rad = 0.0;    // 绝对 yaw（与 Command.yaw 同一约定，rad）
  double pitch_rad = 0.0;  // 绝对 pitch（与 Command.pitch 同一约定，rad）
};

class Controller {
 public:
  // 每帧调用一次。has_target = 本帧 lesson04 是否输出了目标。
  // has_target=false 时返回本帧应由恢复机制发出的云台指令；
  // has_target=true 时输出 control=false（正常跟踪路径负责指令），
  // 并推进 REACQUIRE→TRACKING 的连续确认。
  const SearchCommand& update(bool has_target, TimePoint now) {
    if (has_target) {
      if (mode_ != Mode::TRACKING) {
        // 重新检测到目标：连续 kReacquireFrames 帧确认后才回 TRACKING；
        // 确认期间指令由正常跟踪路径（CA/lesson05）给出。
        if (++reacquire_count_ >= kReacquireFrames) {
          mode_ = Mode::TRACKING;
          reacquire_count_ = 0;
        } else {
          mode_ = Mode::REACQUIRE;
        }
      }
      out_.control = false;
      return out_;
    }

    // ---- 无目标 ----
    const double lost_s =
        lost_since_.time_since_epoch().count() != 0
            ? dt_seconds(now, lost_since_)
            : 0.0;
    switch (mode_) {
      case Mode::TRACKING:
        mode_ = Mode::LOST;
        lost_since_ = now;
        out_ = hold_command();
        break;
      case Mode::LOST:
        if (lost_s > kLostGrace) {
          mode_ = Mode::SEARCH;
          search_start_ = now;
        }
        out_ = hold_command();
        break;
      case Mode::SEARCH: {
        const double t = dt_seconds(now, search_start_);
        if (t > kSearchTimeout) {
          // 有界搜索失败 → 安全退化：被动保持，等待目标自行回到视野。
          mode_ = Mode::HOLD;
          out_ = hold_command();
          break;
        }
        if (!has_trusted_) {
          out_ = SearchCommand{};
          break;
        }
        // 正弦扫描：从最后可信指向出发连续往返，无阶跃；
        // 峰值角速度 amp·2π/P ≈ 0.47 rad/s << 云台限速 2.5 rad/s。
        out_.control = true;
        out_.yaw_rad =
            trusted_yaw_ + kSearchAmp * std::sin(2.0 * kPi * t / kSearchPeriod);
        out_.pitch_rad = trusted_pitch_;
        break;
      }
      case Mode::HOLD:
        out_ = hold_command();
        break;
      case Mode::REACQUIRE:
        // 连续确认期间目标又消失 → 回到 LOST 重新计时。
        mode_ = Mode::LOST;
        lost_since_ = now;
        reacquire_count_ = 0;
        out_ = hold_command();
        break;
    }
    return out_;
  }

  // 有目标且产生有效指令时调用：记录最后可信指向（LOST/SEARCH/HOLD 的锚点）。
  void note_trusted(double yaw_rad, double pitch_rad, TimePoint now) {
    trusted_yaw_ = yaw_rad;
    trusted_pitch_ = pitch_rad;
    has_trusted_ = true;
    last_trusted_time_ = now;
  }

  Mode mode() const { return mode_; }
  int reacquire_count() const { return reacquire_count_; }
  // 最近一次 update() 的输出指令。
  const SearchCommand& command() const { return out_; }

 private:
  static double dt_seconds(TimePoint newer, TimePoint older) {
    return std::chrono::duration<double>(newer - older).count();
  }

  // 最后可信指向的被动保持指令；从未有过可信指向时输出空指令（不编造角度）。
  SearchCommand hold_command() const {
    if (!has_trusted_) return SearchCommand{};
    return SearchCommand{true, trusted_yaw_, trusted_pitch_};
  }

  Mode mode_ = Mode::TRACKING;
  bool has_trusted_ = false;
  double trusted_yaw_ = 0.0;
  double trusted_pitch_ = 0.0;
  TimePoint last_trusted_time_{};
  TimePoint lost_since_{};
  TimePoint search_start_{};
  int reacquire_count_ = 0;
  SearchCommand out_{};
};

}  // namespace recovery
}  // namespace training
