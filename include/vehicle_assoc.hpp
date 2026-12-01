#pragma once
// 整车滤波的跨帧同板观测关联 + 可信度状态机。
//
// associate()：上一帧观测 × 当前帧观测，返回唯一最优同板对（或空）。
//   时间窗 kAssocMaxDt；位置门 = 同板圆周弦长上界 2R·sin(ω_max·dt/2)
//   + 3σ_pos·√2；角度门 = ω_max·dt + 3σ_yaw。多候选取位置最近者。
//
// update_trust()：CA_ONLY → CANDIDATE → ACTIVE 状态机，全部以旋转模型
//   （RM）证据为准：被接受证据 = EKF 接受或 RM 接受（accepted_last_add），
//   一致性参照 = RM 的 ω·dt；进入 ACTIVE 需累计证据 ≥ kActiveLinks 且
//   RM 可做有界预测，保持只看 rm_predict_ok；证据时效只清连续一致性，
//   不清累计证据数。
//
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
// 位置门为随 dt 自适应的弦长门（见 associate()）：
//   gate(dt) = 2·r·sin(ω_max·dt/2) + 3σ_pos·√2
// 其中 ω_max·dt ≤ 3.0×0.3 = 0.9 rad < π，弦长公式在其定义域内单调。
constexpr double kVehicleRadius = 0.21;                     // m，板到车心半径（与 lesson04_tracking.cpp:51 同值）
constexpr double kMaxExpectedOmega = 3.0;                   // rad/s，同板角度变化率物理上限
constexpr double kAssocMaxDt = 0.3;                         // s，同板关联最大时间窗
constexpr double kYawNoiseTol = 3.0 * 0.03;                 // rad，3σ_yaw（σ_yaw=0.03）
// 位置门的测量噪声项：两帧位置差含两个 PnP 测量（σ_pos = 0.008 m），取 3σ·√2。
constexpr double kAssocDistNoise = 3.0 * 0.008 * 1.41421356;  // m ≈ 0.034
constexpr double kConsistencyTolBase = 3.0 * 0.03 * 1.41421356;  // rad，3σ_yaw·√2
constexpr double kConsistencyTolOmegaSigma = 0.1;           // rad/s，σ_ω 一致性容差
constexpr int kCandidateLinks = 10;                         // 进入 CANDIDATE 的累计证据数
constexpr int kActiveLinks = 20;                            // 进入 ACTIVE 的累计证据数
constexpr double kVehicleHoldTimeout = 1.0;                 // s，失联超时（原保持窗口，同上）
// 证据有效期：超过该时长没有关联则连续一致性清零；累计证据数保留。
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
  // 自适应位置门：同板帧间位移的物理上界 = 圆周弦长 2r·sin(ω·dt/2)
  // + 测量噪声（ω≤3.0、dt≤0.3、r=0.21 时上限 ≈0.217 m；换板距离
  // ≈0.30 m 仍在其外）。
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
//   （EKF 接受或旋转模型接受）；omega_dt_pred_rad: RM 的 ω·dt（一致性
//   判据）；geometry_ok: 旋转模型几何有效；rm_predict_ok: 可做有界预测。
inline void update_trust(VehicleFilter& v, TimePoint now,
                         const AssocResult& link, double omega_dt_pred_rad,
                         bool update_accepted, bool geometry_ok,
                         bool rm_predict_ok) {
  if (!v.initialized) {
    return;  // EKF 尚未初始化：保持当前信任状态（RM 证据独立积累）
  }
  // 被接受证据 = EKF 接受或统一模型接受；link 用于一致性检验。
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
