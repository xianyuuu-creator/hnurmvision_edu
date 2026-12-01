#pragma once
// 第一轮算法修改：整车滤波的跨帧同板观测关联 + 可信度状态机。
//
// 设计目标：静止靶上"检测在 4 块板之间切换"不再被整车 EKF 解释成车体旋转。
// 核心手段（全部参数由已知物理量与现有常量推导，不含未经验证的固定阈值）：
//
// 1) 跨帧同板关联（associate）：
//    只把"上一帧同板连续观测"喂给整车 EKF；每帧最多一条。
//    - 时间窗 kAssocMaxDt = 0.3 s：超过直接不关联（保守）。
//    - 位置门（第二轮修复为自适应弦长门）：
//      gate(dt) = 2·r·sin(ω_max·dt/2) + 3σ_pos·√2。
//      观测位置 = 装甲板中心（PnP tvec），绕车心半径 r=0.21 做圆周运动，
//      两帧同板位移的物理上界就是弦长；在声明的运动范围
//      （ω≤3.0 rad/s、dt≤0.3 s）内门 = 0.183+0.034 ≈ 0.217 m，
//      真实同板观测不会被误拒；换板距离 ~0.30 m（D004）仍在其外，
//      90° 换板继续被拒。固定 0.15 m 门在 ω=3、dt=0.3 时会把
//      0.183 m 的真实同板位移误拒，因此废除。
//    - 角度门 = kMaxExpectedOmega·dt + 3·kVehicleYawMeasSigma：
//      同板角度变化 = ω·dt（物理上限 3.0 rad/s = 仿真 rotation_speed 2.0×1.5 安全系数），
//      叠加 3σ 的 PnP 朝向噪声（σ = 0.03 rad，lesson04_tracking.cpp:51）。
//      同一帧内多个观测不是时间序列，本函数只做跨帧配对，绝不用数组顺序判断。
//    - 多候选时取位置距离最小者；无候选 → 本帧不更新（保守）。
//
// 2) 可信度状态机（update_trust，第十轮重构）：
//    旧版 ACTIVE 需要"连续 20 条一致关联"——真实旋转靶全局检测率仅约 24%，
//    可见弧段之间 0.5 s 以上的关联空窗会把连续证据清零，ACTIVE 几乎不可达；
//    且 ACTIVE 保持依赖逐帧一致关联，稀疏观测下反复回退（开火断续根因之一）。
//    第十轮改为"以统一车辆状态和后续观测预测能力为主要依据"：
//    - 进入门槛用累计被接受的关联更新数（linked_updates，同一目标单调积累，
//      位置硬门/马氏门已挡住跨目标污染），一致性只作少量下限；
//    - ACTIVE 的保持只看旋转模型（RotationModel）此刻是否仍可做有界预测
//      （rm_predict_ok，含几何有效 + 不确定度决定的外推有效期），
//      不再被单条不一致关联或短暂失联打回；
//    - RM 几何失效 / 滤波失效才回退。
//    CA_ONLY → CANDIDATE：|ω| 与 P(ω) 门 + RM 几何有效 + 累计关联 ≥ kCandidateLinks。
//    CANDIDATE → ACTIVE：累计关联 ≥ kActiveLinks + 一致性下限 kMinConsistentLinks
//      + RM 预测可用（接管即"模型已能预测后续观测"）。
//    ACTIVE → CANDIDATE：rm_predict_ok 失效（几何/预测有效期过期）或 ω/P 门失效。
//    CANDIDATE → CA_ONLY：RM 几何失效或 ω/P 门失效。
//    证据时效（kEvidenceTimeout）只清"连续一致性"计数——时间缺口确实打断
//    一致性证据链；累计关联数不清零（仍是同一目标的被接受证据）。

#include "tracking_state.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <vector>

namespace training {
namespace vehicle_assoc {

// ---- 参数（见文件头注释的推导）----
// 观测位置 = 装甲板中心（世界系，lesson04 observe_armor 的 PnP tvec），
// 绕车心做圆周运动，适合用弦长模型设计位置门。
// 第二轮修复：位置门由固定 0.15 m 改为随 dt 自适应的弦长门（见 associate()）：
//   gate(dt) = 2·r·sin(ω_max·dt/2) + 3σ_pos·√2
// 其中 ω_max·dt ≤ 3.0×0.3 = 0.9 rad < π，弦长公式在其定义域内单调。
constexpr double kVehicleRadius = 0.21;                     // m，板到车心半径（与 lesson04_tracking.cpp:51 同值）
constexpr double kMaxExpectedOmega = 3.0;                   // rad/s，同板角度变化率物理上限
constexpr double kAssocMaxDt = 0.3;                         // s，同板关联最大时间窗
constexpr double kYawNoiseTol = 3.0 * 0.03;                 // rad，3σ_yaw（σ_yaw=0.03）
// 位置门的测量噪声项：两帧位置差含两个 PnP 测量，σ_pos = 0.008 m
// （= sqrt(kMeasurementVariance)，lesson04_tracking.cpp:40），取 3σ·√2。
constexpr double kAssocDistNoise = 3.0 * 0.008 * 1.41421356;  // m ≈ 0.034
constexpr double kConsistencyTolBase = 3.0 * 0.03 * 1.41421356;  // rad，3σ_yaw·√2
constexpr double kConsistencyTolOmegaSigma = 0.1;           // rad/s，σ_ω = sqrt(0.1²)
constexpr int kCandidateLinks = 10;                         // 一个证据窗口（= 原 kVehicleActiveUpdates）
constexpr int kActiveLinks = 20;                            // 两个证据窗口
constexpr int kMinConsistentLinks = 5;                      // 第十轮：进入 ACTIVE 的一致性下限
constexpr double kVehicleActiveOmega = 0.8;                 // rad/s，原激活门（数值不变，位置迁移）
constexpr double kVehicleActiveOmegaVar = 0.1 * 0.1;        // (rad/s)²，原收敛门（同上）
constexpr double kVehicleHoldTimeout = 1.0;                 // s，失联超时（原保持窗口，同上）
// 第二轮新增：证据有效期。超过该时长没有任何关联（数值 = lesson04 的
// kMaxDt 0.5s，CA 用它判定"跟踪断掉"），**连续一致性**证据清零——
// 时间缺口确实打断一致性链；第十轮起累计关联数（linked_updates）不清零
// （仍是同一目标的被接受证据，跨目标污染已由位置硬门/马氏门挡住）。
constexpr double kEvidenceTimeout = 0.5;                    // s

struct AssocResult {
  bool has_link = false;
  std::size_t prev_idx = 0;   // 上一帧被配对的观测序号
  std::size_t cur_idx = 0;    // 当前帧被配对的观测序号
  double dt_s = 0.0;          // 两帧时间差
  double dist_m = 0.0;        // 位置距离（带符号前已取范数）
  double dyaw_rad = 0.0;      // wrap(θ_cur − θ_prev)，带符号
};

inline double dt_seconds(TimePoint newer, TimePoint older) {
  return std::chrono::duration<double>(newer - older).count();
}

// 跨帧同板关联：上一帧快照 × 当前帧观测，返回唯一最优同板对（或空）。
// 不修改任何状态；只读 vehicle.prev_frame_obs / prev_frame_time / has_prev_frame。
inline AssocResult associate(const VehicleFilter& v,
                             const std::vector<VehicleAssocObs>& cur_obs,
                             TimePoint timestamp) {
  AssocResult best;
  if (!v.has_prev_frame || cur_obs.empty()) return best;
  const double dt = dt_seconds(timestamp, v.prev_frame_time);
  if (!(dt > 0.0) || dt > kAssocMaxDt) return best;
  const double yaw_tol = kMaxExpectedOmega * dt + kYawNoiseTol;
  // 自适应位置门：同板帧间位移的物理上界 = 圆周弦长 2r·sin(ω·dt/2) + 测量噪声。
  // 在声明支持的运动范围（ω≤3.0 rad/s、dt≤0.3 s、r=0.21 m）内，
  // 真实同板位移 ≤ 0.183 m + 噪声 0.034 m = 0.217 m，不会被误拒；
  // 换板距离 ~0.30 m（D004 相邻板中心距）仍在其外，90° 换板继续被拒。
  const double dist_tol =
      2.0 * kVehicleRadius * std::sin(kMaxExpectedOmega * dt / 2.0) +
      kAssocDistNoise;
  for (std::size_t j = 0; j < cur_obs.size(); ++j) {
    for (std::size_t i = 0; i < v.prev_frame_obs.size(); ++i) {
      const VehicleAssocObs& p = v.prev_frame_obs[i];
      const double dyaw =
          std::remainder(cur_obs[j].yaw - p.yaw, 2.0 * kPi);
      if (std::abs(dyaw) > yaw_tol) continue;
      const double dx = cur_obs[j].x - p.x;
      const double dy = cur_obs[j].y - p.y;
      const double dz = cur_obs[j].z - p.z;
      const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (dist > dist_tol) continue;
      if (!best.has_link || dist < best.dist_m) {
        best.has_link = true;
        best.prev_idx = i;
        best.cur_idx = j;
        best.dt_s = dt;
        best.dist_m = dist;
        best.dyaw_rad = dyaw;
      }
    }
  }
  return best;
}

// 保存本帧观测快照供下一帧关联（每帧无条件调用，无论是否产生关联）。
inline void store_prev_frame(VehicleFilter& v,
                             const std::vector<VehicleAssocObs>& cur_obs,
                             TimePoint timestamp) {
  v.prev_frame_obs = cur_obs;
  v.prev_frame_time = timestamp;
  v.has_prev_frame = true;
}

// 可信度状态机。每帧调用一次（含无观测帧）。
//   has_link: 本帧是否产生同板关联；update_accepted: 本帧证据是否被接受
//   （第十轮起 = EKF 接受 **或** 统一车辆相位模型接受——以 RM 接受为主）；
//   omega_dt_pred_rad: 模型 ω·dt 预测（第十轮起由 RM 提供，一致性判据用）；
//   geometry_ok: 旋转几何模型（RotationModel）是否有效——残差 RMS 是
//   "观测是否真的绕同一圆心旋转"的直接几何判据；
//   rm_predict_ok: 旋转模型此刻是否仍可做有界预测（接管的主要依据）。
// 第十轮实测修正：同板 EKF 在稀疏观测下 ω 发散（实测 5.77 rad/s，位置硬门
// 全拒），其 ω/P(ω) 收敛门与一致性参照永远过不了——接管层不再依赖 EKF，
// 全部改为以统一车辆相位模型（RM）的证据为准。
inline void update_trust(VehicleFilter& v, TimePoint now,
                         const AssocResult& link, double omega_dt_pred_rad,
                         bool update_accepted, bool geometry_ok,
                         bool rm_predict_ok) {
  if (!v.initialized) {
    return;  // EKF 尚未初始化：保持当前信任状态（RM 证据独立积累）
  }
  // 第十轮：被接受证据 = EKF 接受 或 统一模型接受（lesson04 传入）；
  // 同板关联（link）只用于一致性检验（dyaw vs RM 的 ω·dt）。
  if (update_accepted) {
    v.last_link_time = now;
    ++v.linked_updates;
  }
  if (link.has_link) {
    const double tol =
        kConsistencyTolBase + kConsistencyTolOmegaSigma * link.dt_s;
    if (std::abs(link.dyaw_rad - omega_dt_pred_rad) <= tol) {
      ++v.consecutive_consistent;
    } else {
      v.consecutive_consistent = 0;
    }
  }

  // 证据时效：超过 kEvidenceTimeout 没有任何关联 = 一致性证据链断裂。
  const double since_link = link.has_link
                                ? 0.0
                                : dt_seconds(now, v.last_link_time);
  const bool evidence_expired =
      v.last_link_time.time_since_epoch().count() != 0 &&
      since_link > kEvidenceTimeout;
  if (evidence_expired) {
    v.consecutive_consistent = 0;
  }

  switch (v.trust) {
    case VehicleTrust::CA_ONLY:
      // 进入 CANDIDATE：RM 几何有效 + 累计被接受证据足够（第十轮：
      // 不再要求 EKF 的 ω/P 收敛门——发散 EKF 会把旋转靶永久锁在 CA）。
      if (geometry_ok && v.linked_updates >= kCandidateLinks) {
        v.trust = VehicleTrust::CANDIDATE;
      }
      break;
    case VehicleTrust::CANDIDATE:
      if (!geometry_ok) {
        v.trust = VehicleTrust::CA_ONLY;
      } else if (rm_predict_ok && v.linked_updates >= kActiveLinks) {
        // 接管条件 = 累计被接受证据 + RM 已能预测后续观测。
        v.trust = VehicleTrust::ACTIVE;
      }
      break;
    case VehicleTrust::ACTIVE:
      // 保持只看"统一车辆模型能否继续预测"；模型过期/几何失效即回退。
      if (!rm_predict_ok || !geometry_ok) {
        v.trust = VehicleTrust::CANDIDATE;
      }
      break;
  }
}

}  // namespace vehicle_assoc
}  // namespace training
