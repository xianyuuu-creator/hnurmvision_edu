#pragma once
// 整车模型驱动的装甲板安装几何（纯逻辑，无 ROS 依赖）。
//
// 每块物理装甲板在车体坐标系（原点 = 旋转中心 C，x 轴 = 统一车辆相位 0
// 方向，随车体旋转）中维护固定的 4 角点安装几何——T_world_vehicle(t) ×
// T_vehicle_plate[i] × P_local 的展开形式：p_world(t) = C + R(θ(t))·p_vehicle。
// 角点顺序与检测一致（左上/右上/右下/左下，面向板外侧看）。
//
// 估计：检测角点经 PnP 得到世界坐标，反变换回车体坐标系（R(θ)ᵀ·(p_w−C)），
// 按物理板身份（槽位）做多帧鲁棒估计（帧级共面/边长门 + 逐角点更新门 +
// EMA + 法线一致性门），拒绝单帧错误观测造成的几何跳变。板身份随物理板
// 持久绑定：目标板切换、短暂丢检、RotationModel 槽位关联都不重置安装
// 几何；只有 RotationModel 换靶重锚定（generation 变化）才清空。
//
// 几何默认先验 = 标准小装甲矩形（140×60 mm，法线 = 径向）；观测逐步把
// 各板几何校正为真实安装形态（上窄下宽、上下边前后偏移、安装倾角、
// 独立高度）——检测观测只用于校正模型参数，不每帧替换预测几何。
// 世界角点外推 corners_world() 用统一相位模型 T_world_vehicle(t)；
// 预测框、hit_solver、弹道命中判定共用同一套角点。
//
#include "types.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace training {
namespace plate_geom {

// ---- 估计参数 ----
constexpr double kCornerGate = 0.045;        // m，逐角点更新门（≈7σ_pos）
constexpr double kNormalConsistency = 0.90;  // 帧法线与当前估计法线一致性（cos）
constexpr double kCoplanarGate = 0.02;       // m，帧内 4 角点共面残差门
constexpr double kMinEdge = 0.04;            // m，板边长物理范围
constexpr double kMaxEdge = 0.30;            // m
constexpr double kEmaGain = 0.3;             // 参数更新增益
constexpr int kConfidenceSamples = 30;       // 置信度饱和样本数

class Model {
 public:
  void reset() {
    for (Plate& p : plates_) p = Plate{};
  }

  // 每帧每条可靠检测调用一次（slot 由 RotationModel 槽位关联给出，物理
  // 板身份）。world_corners 为该板 PnP 位姿下的 4 角点世界坐标（左上/
  // 右上/右下/左下），center_w/theta 为该观测时刻的旋转中心与统一车辆
  // 相位，plate_count 为板数。
  void update(int slot, const Eigen::Vector3d world_corners[4],
              const Eigen::Vector3d& center_w, double theta, int plate_count) {
    if (slot < 0 || slot >= 8 || plate_count <= 0) return;
    Plate& p = plates_[slot];
    // 反变换到车体坐标系：p_v = R(θ)ᵀ·(p_w − C)，R = [u(θ), t(θ), ẑ]。
    const Eigen::Vector3d u(std::cos(theta), std::sin(theta), 0.0);
    const Eigen::Vector3d t(-std::sin(theta), std::cos(theta), 0.0);
    Eigen::Vector3d cv[4];
    for (int k = 0; k < 4; ++k) {
      const Eigen::Vector3d rel = world_corners[k] - center_w;
      cv[k] = Eigen::Vector3d(rel.dot(u), rel.dot(t), rel.z());
    }
    // ---- 帧级一致性：边长、共面性、法线朝向 ----
    const Eigen::Vector3d e_top = cv[1] - cv[0];
    const Eigen::Vector3d e_left = cv[3] - cv[0];
    if (!(e_top.norm() >= kMinEdge && e_top.norm() <= kMaxEdge &&
          e_left.norm() >= kMinEdge && e_left.norm() <= kMaxEdge)) {
      ++p.rejections;
      return;
    }
    const Eigen::Vector3d n = e_top.cross(e_left);
    const double area = n.norm();
    if (area < 1e-6) {
      ++p.rejections;
      return;
    }
    const Eigen::Vector3d n_hat = n / area;
    // 共面残差：第 4 角点到前三角面的距离。
    if (std::abs((cv[2] - cv[0]).dot(n_hat)) > kCoplanarGate) {
      ++p.rejections;
      return;
    }
    // 法线朝向：角点序保证 n_hat 为板正面法线（指向板外侧，即车体坐标
    // 系中的反径向）。镜像角点序/错配板会使法线反向 → 拒绝整帧，保护
    // 板身份与几何稳定。
    const double slot_step = 2.0 * kPi / plate_count;
    const Eigen::Vector3d radial(std::cos(slot * slot_step),
                                 std::sin(slot * slot_step), 0.0);
    if (n_hat.dot(radial) > -0.5) {
      ++p.rejections;
      return;
    }
    // ---- 参数更新（有置信度门控）----
    if (!p.has_geom) {
      for (int k = 0; k < 4; ++k) p.corners[k] = cv[k];
      p.normal = n_hat;
      p.has_geom = true;
      p.samples = 1;
      p.confidence = 0.1;
      return;
    }
    for (int k = 0; k < 4; ++k) {
      if ((cv[k] - p.corners[k]).norm() > kCornerGate) {
        ++p.rejections;
        return;
      }
    }
    if (p.normal.dot(n_hat) < kNormalConsistency) {
      ++p.rejections;
      return;
    }
    for (int k = 0; k < 4; ++k) {
      p.corners[k] = (1.0 - kEmaGain) * p.corners[k] + kEmaGain * cv[k];
    }
    p.normal = ((1.0 - kEmaGain) * p.normal + kEmaGain * n_hat).normalized();
    ++p.samples;
    // 置信度 = 样本数饱和 × 接受率（拒帧比例长期才压低，不随时间累计）。
    const double total = p.samples + p.rejections;
    p.confidence =
        std::min(1.0, p.samples / double(kConfidenceSamples)) *
        (p.samples / std::max(total, 1.0));
  }

  bool has_geom(int slot) const {
    return slot >= 0 && slot < 8 && plates_[slot].has_geom;
  }
  double confidence(int slot) const {
    return (slot >= 0 && slot < 8) ? plates_[slot].confidence : 0.0;
  }
  int samples(int slot) const {
    return (slot >= 0 && slot < 8) ? plates_[slot].samples : 0;
  }
  // 车体坐标系 4 角点（仅 has_geom 时有意义）。
  const Eigen::Vector3d* corners(int slot) const {
    return (slot >= 0 && slot < 8) ? plates_[slot].corners : nullptr;
  }

  // 输出到 PlateGeometrySet（供 Target/hit_solver/画面预测共用）。
  void export_set(PlateGeometrySet& set, int plate_count) const {
    for (int i = 0; i < plate_count && i < 8; ++i) {
      set.has[i] = plates_[i].has_geom;
      for (int k = 0; k < 4; ++k) set.corners[i][k] = plates_[i].corners[k];
    }
  }

 private:
  struct Plate {
    bool has_geom = false;
    int samples = 0;
    int rejections = 0;
    double confidence = 0.0;
    Eigen::Vector3d corners[4] = {};
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  };
  Plate plates_[8];
};

// 车体坐标系角点 → 未来 lead 时刻的世界角点（T_world_vehicle(t)，统一
// 相位模型外推）。center_w 为 lead 时刻的旋转中心（含车心平移，若为 0
// 平移则传 center 即可）。预测框与 hit_solver::plate_pose 共用本函数。
inline void corners_world(const Eigen::Vector3d& center_w, double theta_now,
                          double omega, double alpha, double lead,
                          const Eigen::Vector3d corners_v[4],
                          Eigen::Vector3d out[4]) {
  const double th = theta_now + omega * lead + 0.5 * alpha * lead * lead;
  const Eigen::Vector3d u(std::cos(th), std::sin(th), 0.0);
  const Eigen::Vector3d t(-std::sin(th), std::cos(th), 0.0);
  for (int k = 0; k < 4; ++k) {
    const Eigen::Vector3d& c = corners_v[k];
    out[k] = center_w + c.x() * u + c.y() * t + Eigen::Vector3d(0.0, 0.0, c.z());
  }
}

}  // namespace plate_geom
}  // namespace training
