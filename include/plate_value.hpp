#pragma once
// 旋转靶选板：预测装甲板的真实投影面积比较（纯逻辑，无 ROS）。
//
// 取代 E011–E020 的滚动时域价值优化（价值积分/p_hit 累加/τ 网格/切换
// 成本/WAITING/多级启动确认已删除）。历史出处：E011 之前（4aa02dd，
// 第十/十一轮）的选板在统一命中时刻逐板评估，选"实际可命中"的最正对
// 板，并用 PlateLock 滞回（候选需明显更优连续 3 帧、锁定板不可命中才
// 立即换）防相邻帧横跳；当时"最正对"由入射角度量（等价于等尺寸板的
// 投影面积）。本轮改为用户口径的**真实投影面积**：
//   1) rotation::Model 预测整车姿态 → plate_pose 外推各板真实三维四角
//      点（整车安装几何：梯形/倾角/高度差都在内，不用固定矩形）；
//   2) 把角点按"从枪口看过去"的方向投影到垂直视线的平面，四边形
//      Shoelace 公式求实际投影面积——侧转时面积自然缩小（不是 cos
//      近似，是角点投影的真实结果）；
//   3) 统一预测时刻（弹道解的命中时刻）比较全部可见且可命中板的面积，
//      取最大者；
//   4) 滞回：锁定板仍可命中时保持；候选板需连续确认才切换（防面积
//      微小波动反复换板）；锁定板不可命中（不可见/背面/入射角超限）时
//      连续 kAreaSafetyConfirmFrames 帧确认后切到"窗口余量足够"的
//      面积最大者（候选需在命中时刻可攻击且入射角 ≤ 60°−17° 余量，
//      防切进即将转出攻击窗口的板）。普通面积优势切换路径已删除，
//      只保留 ρ < kAreaForceRatio 强制换板。
// 物理板身份 = 槽位；切换只改目标槽位，不触碰整车状态与安装几何。
// 选板、弹道解算、云台瞄准、画面预测框由 rotating_fire 统一为同一块板、
// 同一命中时刻。
//
#include "hit_solver.hpp"
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_value {

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

// ---- 面积选板参数 ----
constexpr int kAreaConfirmFrames = 3;       // 候选连续更优帧数（防单帧噪声横跳）
// 安全路径确认帧数：锁定板需连续这么多帧不可攻击才切换。eval_plate 的
// 入射角门在 60° 窗口边缘与可见性判定有单帧抖动——旧"立即切换"语义
// 会把边缘抖动变成换板-换回链（实测旋转日志 2→1→2→1 连续三切换、
// 180s 490 次 GIMBAL 停火）。确认期间锁定板本就打不到（开火已按
// BALLISTIC 停），等待不损失任何射击窗口。
constexpr int kAreaSafetyConfirmFrames = 2;
// 候选板窗口余量：候选需在命中时刻可攻击且入射角 ≤ kMaxImpactAngle −
// margin 才进入候选集。依据：切换后实际发射时刻 = 新板到达约束重解的
// 命中时刻，比本次评估时刻晚 稳态确认（≈2 帧 @30Hz ≈0.07s）+ 到达顺延
// （典型 0.05–0.15s）≈ 0.12–0.22s；× 训练转速 ω≈2 rad/s ≈ 14–25°。
// 取 17° 保守下限（margin 过大反而制造无候选空窗）。没有余量的板在
// 顺延后的实际命中时刻已经转出攻击窗口——切换进去就是错过射击窗口。
constexpr double kSwitchTargetMargin = 0.30;  // rad ≈ 17°
// 强制换板阈值：ρ = 锁定板投影面积 / 最大候选板投影面积 < kAreaForceRatio
// 时直接启动换板（普通面积优势路径已删除，这是唯一主动换板路径）。候选集
// {0.8, 0.7, 0.6} 由 ρ(t) 离线扫描给出（统一矩形板 ω=2：ρ 在锁定板入射角
// ~47° 跌破 1、50°=0.815、55°=0.660、60°=0）；0.7 ≈ 入射角 53°，位于
// "锁定板已明显落后但仍在可攻击窗口"的中段。现有仿真日志无逐帧面积，
// 无法做每阈值 DPS 对比——0.7 为中间候选默认值，**非实测最优**；待带
// 逐帧 ρ 日志的多轮仿真（每阈值 ≥2 轮）标定。
constexpr double kAreaForceRatio = 0.7;
// 攻击价值明显流失阈值：ρ 低于它时锁定板已明显失去攻击价值，强制换板
// 不被换板短防抖阻止（防抖只约束 ρ 尚不深的临界区，防阈值附近反复切换）。
constexpr double kAreaForceLostRatio = 0.5;
constexpr int kAreaSwitchDwellFrames = 6;   // 换板短防抖（≈0.2 s @30 Hz）：强制换板
                                            // 的临界区防抖（ρ 深时不受限；安全路径不受限）

// 4 角点在"从观察者（枪口）看过去"的视平面上的真实投影面积：把角点
// 投影到 ⊥(板心−观察者) 的平面（正交投影，平面内平移不改变面积），
// 四边形 Shoelace 公式。对平四边形严格等于 板面真实面积 × |入射角余弦|
// ——侧对时面积自然缩到 0；安装倾角/梯形/高度差全部体现在角点里，
// 不是固定宽度框或简单 cos 近似。
inline double projected_area(const Eigen::Vector3d corners[4],
                             const Eigen::Vector3d& observer) {
  const Eigen::Vector3d center =
      0.25 * (corners[0] + corners[1] + corners[2] + corners[3]);
  Eigen::Vector3d d = center - observer;
  const double dl = d.norm();
  if (!(dl > 1e-6)) return 0.0;
  d /= dl;
  // 视平面基向量（u, v ⊥ d）。
  Eigen::Vector3d u =
      (std::abs(d.z()) < 0.9) ? d.cross(Eigen::Vector3d::UnitZ()).normalized()
                              : d.cross(Eigen::Vector3d::UnitX()).normalized();
  const Eigen::Vector3d v = d.cross(u);
  double twice = 0.0;
  for (int k = 0; k < 4; ++k) {
    const Eigen::Vector3d& a = corners[k];
    const Eigen::Vector3d& b = corners[(k + 1) % 4];
    const Eigen::Vector2d pa(a.dot(u), a.dot(v));
    const Eigen::Vector2d pb(b.dot(u), b.dot(v));
    twice += pa.x() * pb.y() - pb.x() * pa.y();
  }
  return std::abs(twice) * 0.5;
}

// 面积选板器（替代原滚动时域 SwitchController）。
// 调用方每帧用锁定板解弹道得到统一预测时刻 lead，再调 update(hs, lead,
// muzzle) 返回本帧应攻击的槽位与锁定板面积（诊断）。切换滞回在内部维护。
class AreaSelector {
 public:
  void reset() {
    slot_ = -1;
    candidate_ = -1;
    confirm_ = 0;
    switch_count_ = 0;
    locked_area_ = 0.0;
    unattackable_frames_ = 0;
  }
  void set_locked(int slot) {
    if (slot < 0) return;
    slot_ = slot;
    candidate_ = -1;
    confirm_ = 0;
    locked_area_ = 0.0;
    unattackable_frames_ = 0;
  }
  bool locked() const { return slot_ >= 0; }
  int slot() const { return slot_; }
  int switch_count() const { return switch_count_; }
  double locked_area() const { return locked_area_; }

  // 统一预测时刻（lead）的选板：逐板取 plate_pose 真实四角点 → 可命中
  // 性（eval_plate 全几何检查：射线-板面交点 + 真实四边形 + 可见性，
  // 入射角门 ≤60°）→ 投影面积；面积最大的可攻击板为候选。切换规则：
  //   1) 锁定板不可攻击：立即切到候选（安全路径）；
  //   2) 强制换板：ρ = 锁定板面积 / 最大候选面积 < kAreaForceRatio 时
  //      走候选连续确认链（普通面积优势路径已删除）。换板短防抖只约束
  //      ρ 尚不深的临界区（ρ ≥ kAreaForceLostRatio），锁定板攻击价值
  //      已明显流失时不阻止强制换板。
  // 返回本帧目标槽位；out_locked_area 输出锁定板面积。
  int update(const hit_solver::Input& hs, double lead,
             const Eigen::Vector3d& muzzle, double* out_locked_area) {
    if (out_locked_area) *out_locked_area = 0.0;
    ++frames_since_switch_;
    const int np = std::min(hs.plate_count, 8);
    int best_slot = -1;
    double best_area = 0.0;
    for (int i = 0; i < np; ++i) {
      const hit_solver::PlatePose pose = hit_solver::plate_pose(hs, lead, i);
      double impact = 0.0;
      bool inter_ok = false;
      hit_solver::eval_plate(hs, lead, i, muzzle, &impact, &inter_ok);
      // 候选集 = 命中时刻可攻击 且 窗口余量足够 的板：切换后实际发射
      // 时刻（到达约束重解）晚于本次评估时刻，没有余量的板届时已经
      // 转出攻击窗口（切换进去即错过射击窗口）。
      if (!inter_ok ||
          impact > hit_solver::kMaxImpactAngle - kSwitchTargetMargin)
        continue;
      const double area = projected_area(pose.corners, muzzle);
      if (area > best_area) {
        best_area = area;
        best_slot = i;
      }
    }
    if (best_slot < 0) {
      // 无任何可攻击板：保持锁定（开火门按 BALLISTIC 停火）。
      if (out_locked_area) *out_locked_area = locked_area_;
      return slot_;
    }
    if (slot_ < 0 || slot_ >= np) {
      slot_ = best_slot;
      locked_area_ = best_area;
      if (out_locked_area) *out_locked_area = locked_area_;
      return slot_;
    }
    // 锁定板可攻击性与本帧面积（与候选同一口径、同一预测时刻）。
    double locked_impact = 0.0;
    bool locked_inter = false;
    hit_solver::eval_plate(hs, lead, slot_, muzzle, &locked_impact,
                           &locked_inter);
    const bool locked_attackable =
        locked_inter && locked_impact <= hit_solver::kMaxImpactAngle;
    double locked_area_now = 0.0;
    if (slot_ >= 0) {
      const hit_solver::PlatePose pose =
          hit_solver::plate_pose(hs, lead, slot_);
      locked_area_now = projected_area(pose.corners, muzzle);
    }
    locked_area_ = locked_area_now;  // 滞回基准每帧刷新（θ 渐进，基准新鲜）
    rho_ = (best_slot == slot_)
               ? 1.0
               : (locked_area_now / std::max(best_area, 1e-12));
    if (best_slot == slot_) {
      candidate_ = -1;
      confirm_ = 0;
      if (out_locked_area) *out_locked_area = locked_area_;
      return slot_;
    }
    if (!locked_attackable) {
      // 安全路径（锁定板不可攻击）：需连续 kAreaSafetyConfirmFrames 帧
      // 确认才切换——窗口边缘的入射角/可见性单帧抖动不再触发换板-换回
      // 链（旧"立即切换"语义无任何滞回）。确认期间锁定板本就打不到
      // （开火已按 BALLISTIC 停），等待不损失射击窗口。
      if (++unattackable_frames_ >= kAreaSafetyConfirmFrames) {
        slot_ = best_slot;
        ++switch_count_;
        candidate_ = -1;
        confirm_ = 0;
        frames_since_switch_ = 0;
        unattackable_frames_ = 0;
        if (out_locked_area) *out_locked_area = locked_area_;
        return slot_;
      }
      if (out_locked_area) *out_locked_area = locked_area_;
      return slot_;
    }
    unattackable_frames_ = 0;
    // 强制换板（ρ < kAreaForceRatio）：锁定板投影面积明显落后于最大候选
    // 时走候选连续确认链（普通面积优势路径已删除）。
    // ρ 触发只代表锁定板已明显变窄，仍需同一候选连续出现，避免临界帧
    // 的最大面积候选抖动直接改变物理板身份。换板短防抖只约束 ρ 尚不深
    // 的临界区（ρ ≥ kAreaForceLostRatio 时防抖生效）；锁定板攻击价值已
    // 明显流失（ρ < kAreaForceLostRatio）时不阻止强制换板。
    const bool force_switch = rho_ < kAreaForceRatio;
    const bool clearly_lost = rho_ < kAreaForceLostRatio;
    if (force_switch) {
      if (candidate_ == best_slot) {
        ++confirm_;
      } else {
        candidate_ = best_slot;
        confirm_ = 1;
      }
    } else {
      candidate_ = -1;
      confirm_ = 0;
    }
    if (candidate_ == best_slot && confirm_ >= kAreaConfirmFrames &&
        (clearly_lost || frames_since_switch_ >= kAreaSwitchDwellFrames)) {
      slot_ = best_slot;
      ++switch_count_;
      candidate_ = -1;
      confirm_ = 0;
      frames_since_switch_ = 0;
    }
    if (out_locked_area) *out_locked_area = locked_area_;
    return slot_;
  }

  // 本帧 ρ = 锁定板投影面积 / 最大候选板投影面积（诊断；锁定板为最大
  // 候选时 = 1.0）。
  double rho() const { return rho_; }

 private:
  int slot_ = -1;
  int candidate_ = -1;
  int confirm_ = 0;
  int switch_count_ = 0;
  double locked_area_ = 0.0;
  double rho_ = 1.0;
  int frames_since_switch_ = 1000;  // 上次切换以来的帧数（防抖计时）
  int unattackable_frames_ = 0;     // 锁定板连续不可攻击帧数（安全路径确认）
};

}  // namespace plate_value
}  // namespace training
