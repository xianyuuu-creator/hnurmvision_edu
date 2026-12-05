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
// 几何启用门：置信度达到它才允许学习几何进入下游（export_set/hit_solver/
// 反解中心），此前一律用默认矩形先验——低样本数下首次观测就把几何注入
// 下游，会把噪声/错误原点锚定进整车模型。
constexpr double kTrustConfidence = 0.5;
// 物理装甲板固定矩形尺寸（与 hit_solver 默认先验 140×60 mm 一致）：
// 图像里的梯形来自透视投影，不属于物理模型——角点 EMA 只估计刚体
// 位姿（中心/顶边方向/法线），4 角点必须约束回固定矩形，不允许逐角点
// 独立 EMA 把物理矩形逐渐变形。
constexpr double kPlateHalfWidth = 0.070;   // m
constexpr double kPlateHalfHeight = 0.030;  // m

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
      rectify(p);  // 首次存储同样约束回固定矩形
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
    rectify(p);  // 角点 EMA 后约束回固定矩形（物理尺寸不变形）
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
  // 几何是否可信（置信度门）：只有足够多稳定观测后才允许学习几何进入
  // 下游（export_set/hit_solver/反解中心），此前用默认矩形先验。
  bool trusted(int slot) const {
    return slot >= 0 && slot < 8 && plates_[slot].has_geom &&
           plates_[slot].confidence >= kTrustConfidence;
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
  // 只输出达到置信度门的几何（trusted）；未达门用默认矩形先验。
  void export_set(PlateGeometrySet& set, int plate_count) const {
    for (int i = 0; i < plate_count && i < 8; ++i) {
      set.has[i] = trusted(i);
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

  // 刚体矩形约束：由 4 角点估计中心/顶边方向/法线，把角点重生成固定
  // 尺寸矩形（角点序 左上/右上/右下/左下 保持）。物理板尺寸不变，图像
  // 梯形由透视投影产生，不进物理模型。
  static void rectify(Plate& p) {
    const Eigen::Vector3d center =
        0.25 * (p.corners[0] + p.corners[1] + p.corners[2] + p.corners[3]);
    Eigen::Vector3d u = p.corners[1] - p.corners[0];
    const double ul = u.norm();
    if (ul < 1e-9) return;
    u /= ul;
    const Eigen::Vector3d n = p.normal.normalized();
    Eigen::Vector3d v = n.cross(u);
    const double vl = v.norm();
    if (vl < 1e-9) return;
    v /= vl;
    p.corners[0] = center - kPlateHalfWidth * u + kPlateHalfHeight * v;
    p.corners[1] = center + kPlateHalfWidth * u + kPlateHalfHeight * v;
    p.corners[2] = center + kPlateHalfWidth * u - kPlateHalfHeight * v;
    p.corners[3] = center - kPlateHalfWidth * u - kPlateHalfHeight * v;
  }
};

// ---- 板可见性（正反面 + 车体遮挡，全部由三维几何判定）----
// 观察者（相机/枪口）能否看到该板正面。n_front = (c1−c0)×(c3−c0)
// （与 hit_solver::plate_pose 同一正面法线约定，指向枪一侧；外法线
// u(φ) 则相反）。vehicle_center 为车体旋转中心（同一世界系），作为
// 正反面/遮挡判定的参考点（不能用板自身中心：板中心相对车心有径向
// 偏移，侧对附近会把边界带歪 ~4°）。判定：
//   BACKFACE：观察者位于板背面半空间（正面法线背离观察者）；
//   OCCLUDED：观察者不在车体径向外侧半空间（板在车身另一侧，被车体/
//             对面板遮挡；径向外侧 = 正面法线水平分量的反方向）；
//   INVALID ：角点退化（零面积/非有限）。
// 侧对相机时投影四边形天然缩成一条线，可见性仍按三维几何判定，不设
// 人为最小宽度。
enum class Visibility {
  INVALID,   // 角点退化/非有限
  BACKFACE,  // 观察者在板背面（正面法线背离观察者）
  OCCLUDED,  // 板在车身远侧（被车体遮挡）
  VISIBLE,   // 正面可见
};

inline Visibility visibility_of(const Eigen::Vector3d corners_world[4],
                                const Eigen::Vector3d& observer,
                                const Eigen::Vector3d& vehicle_center) {
  if (!observer.allFinite() || !vehicle_center.allFinite())
    return Visibility::INVALID;
  for (int k = 0; k < 4; ++k) {
    if (!corners_world[k].allFinite()) return Visibility::INVALID;
  }
  const Eigen::Vector3d n = (corners_world[1] - corners_world[0])
                                .cross(corners_world[3] - corners_world[0]);
  const double area = n.norm();
  if (!(area > 1e-9)) return Visibility::INVALID;
  const Eigen::Vector3d n_hat = n / area;
  // 正反面：观察者必须在板正面半空间（n_hat 指向枪一侧，故背离观察者
  // 即背面板）；参考点取车心，避免板中心径向偏移扭曲侧对边界。
  if (n_hat.dot(observer - vehicle_center) >= 0.0)
    return Visibility::BACKFACE;
  // 遮挡：观察者必须在车体径向外侧半空间。径向外侧 = 正面法线水平分量
  // 的反方向（外法线 u(φ) 的水平分量）；板面近似水平（法线无水平分量）
  // 时无法判定遮挡，跳过该项。
  const double nx = std::hypot(n_hat.x(), n_hat.y());
  if (nx > 1e-6) {
    const Eigen::Vector3d outward(-n_hat.x() / nx, -n_hat.y() / nx, 0.0);
    if (outward.dot(observer - vehicle_center) <= 0.0)
      return Visibility::OCCLUDED;
  }
  return Visibility::VISIBLE;
}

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

// 车体坐标系角点在 lead 时刻的世界速度（T_world_vehicle(t) 对时间求导）：
// d/dt[R(θ)·p_v] = ω_eff·(c.x·t̂(θ) − c.y·û(θ))，ω_eff = ω + α·lead，加车
// 心速度。与 corners_world 同一几何链——安装偏航/倾角/高度差都体现在
// p_v 里，视线角速度等派生量用真实板面运动而不是整圆近似。
inline Eigen::Vector3d corner_velocity(const Eigen::Vector3d& center_velocity,
                                       double theta_now, double omega,
                                       double alpha, double lead,
                                       const Eigen::Vector3d& corner_v) {
  const double th = theta_now + omega * lead + 0.5 * alpha * lead * lead;
  const double w = omega + alpha * lead;
  return center_velocity +
         w * (corner_v.x() * Eigen::Vector3d(-std::sin(th), std::cos(th), 0.0) -
              corner_v.y() * Eigen::Vector3d(std::cos(th), std::sin(th), 0.0));
}

// 板中心（角点均值）在 lead 时刻的世界速度：刚体安装几何下任一角点的
// 导数相同，取均值抑制数值差异；与 plate_pose().position 同一几何链。
inline Eigen::Vector3d plate_center_velocity(
    const Eigen::Vector3d& center_velocity, double theta_now, double omega,
    double alpha, double lead, const Eigen::Vector3d corners_v[4]) {
  const Eigen::Vector3d mean =
      0.25 * (corners_v[0] + corners_v[1] + corners_v[2] + corners_v[3]);
  return corner_velocity(center_velocity, theta_now, omega, alpha, lead, mean);
}

}  // namespace plate_geom
}  // namespace training
