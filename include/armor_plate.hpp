#pragma once
// 装甲板统一矩形几何模型（E028 任务二，纯逻辑、无 ROS/IO 依赖）。
//
// 真实装甲板 = 矩形。所有路径（PnP 观测、EKF 观测模型、预测框投影、
// 命中检查默认先验）共用本文件的一套定义，禁止各自内联一份尺寸/角点。
//
// 物体局部坐标系（单位：m）：
//   z 轴 = 板外法线（正面，指向枪一侧）；板面 = z=0 平面；
//   x 轴 = 面向板正面看时的"右"（图像 +u 方向）；
//   y 轴 = 面向板正面看时的"下"（图像 +v 方向，与图像 y 向下一致）；
//   原点 = 板面几何中心。
// 四角（左上/右上/右下/左下，与检测角点序一致）：
//   左上 (-w/2, -h/2, 0)、右上 ( w/2, -h/2, 0)、
//   右下 ( w/2,  h/2, 0)、左下 (-w/2,  h/2, 0)。
// 图像中的四边形因透视可以呈梯形——本模型只规定三维矩形，投影结果
// 随观察角度自然变形，不允许把图像四边形强行拉成矩形。
//
// 世界系摆放（讲义世界系：x 前、y 左、z 上；单位 m）：
//   板心 p、板外法线水平朝向角 ψ（world_yaw = atan2(n_y, n_x)，指向
//   枪一侧）。n(ψ) = (cosψ, sinψ, 0)；板"右" r̂(ψ) = (-sinψ, cosψ, 0)
//   （ψ=π 即板面朝 -x 时 r̂ = -ŷ = 世界右）；板"下" = -ẑ。
//   角点世界坐标 = p + r̂(ψ)·lx + (-ẑ)·ly。
//
// 尺寸标定（lessons/lesson04 原 kArmorWidth/Height）：标准小装甲标称
// 135×55 mm，但第三讲四边形取两条灯条外侧长边，仿真器实际几何测得
// 140×60 mm；用 140×60 时重投影误差约 0.05 px 且与 TF 真值一致。
#include <array>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace training {
namespace armor_plate {

constexpr double kWidth = 0.140;   // m，板面水平边长（检测四边形口径）
constexpr double kHeight = 0.060;  // m，板面垂直边长（检测四边形口径）

// PnP 物体点（板局部坐标系，左上/右上/右下/左下；与图像角点同序）。
inline const std::array<cv::Point3f, 4>& object_points() {
  static const std::array<cv::Point3f, 4> points = {{
      {-static_cast<float>(kWidth) / 2.0f, -static_cast<float>(kHeight) / 2.0f,
       0.0f},  // 左上
      {static_cast<float>(kWidth) / 2.0f, -static_cast<float>(kHeight) / 2.0f,
       0.0f},  // 右上
      {static_cast<float>(kWidth) / 2.0f, static_cast<float>(kHeight) / 2.0f,
       0.0f},  // 右下
      {-static_cast<float>(kWidth) / 2.0f, static_cast<float>(kHeight) / 2.0f,
       0.0f},  // 左下
  }};
  return points;
}

// 板心 p、外法线水平朝向 ψ（世界系）下的 4 角点世界坐标（左上/右上/
// 右下/左下）。与 observe_armor 的 PnP 位姿链（rvec 第三列为板外法线）
// 同一约定。
inline std::array<Eigen::Vector3d, 4> corners_world(const Eigen::Vector3d& p,
                                                    double yaw) {
  const Eigen::Vector3d right(-std::sin(yaw), std::cos(yaw), 0.0);
  std::array<Eigen::Vector3d, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) {
    const cv::Point3f& obj = object_points()[i];
    out[i] = p + right * obj.x - Eigen::Vector3d::UnitZ() * obj.y;
  }
  return out;
}

}  // namespace armor_plate
}  // namespace training
