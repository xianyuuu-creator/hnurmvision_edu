#include "lessons.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace training {
namespace {

// 一条点亮的灯条。rect 用于配对评分；rotated/quad 用于输出真实角点。
struct LightBar {
  cv::Rect rect;
  cv::RotatedRect rotated;
  std::array<cv::Point2f, 4> quad{};
  double angle = 0.0;     // 长边方向，范围 [0, 180)
  double brightness = 0;  // 灯条区域平均灰度，用于配对时的一致性检查
};

double long_edge_angle(const cv::RotatedRect& rotated) {
  double angle = rotated.angle;
  // OpenCV 的 angle 描述 size.width 那条边的方向；长边是另一条边时加 90°。
  if (rotated.size.width < rotated.size.height) {
    angle += 90.0;
  }
  return std::fmod(angle + 180.0, 180.0);
}

// 取灯条朝外（远离另一条灯条）的那条长边的两个端点。
//
// minAreaRect::points() 给出的四个点是环序，所以 (0,1)(2,3) 与 (1,2)(3,0)
// 分别是两组对边。先比较两组边长之和，长的那组是灯条的两条长边；再比较
// 两条长边的中点，离另一条灯条中心更远的一条就是外侧长边。
//
// 不能像旧版那样把四个角直接按 axis 投影取最小/最大两个：装甲板偏航时
// 灯条在图像里被压扁，短边的两个角点可能恰好落在投影两端，取回来的是
// 一条只有几像素的短边，四边形画出来会退化成三角形。
std::array<cv::Point2f, 2> outer_long_edge(const LightBar& bar,
                                           const cv::Point2f& partner_center) {
  const auto& q = bar.quad;
  const double pair_a = cv::norm(q[0] - q[1]) + cv::norm(q[2] - q[3]);
  const double pair_b = cv::norm(q[1] - q[2]) + cv::norm(q[3] - q[0]);

  std::array<cv::Point2f, 2> edge_a;
  std::array<cv::Point2f, 2> edge_b;
  if (pair_a >= pair_b) {
    edge_a = {q[0], q[1]};
    edge_b = {q[2], q[3]};
  } else {
    edge_a = {q[1], q[2]};
    edge_b = {q[3], q[0]};
  }

  const cv::Point2f mid_a = 0.5f * (edge_a[0] + edge_a[1]);
  const cv::Point2f mid_b = 0.5f * (edge_b[0] + edge_b[1]);
  return cv::norm(mid_a - partner_center) >= cv::norm(mid_b - partner_center)
             ? edge_a
             : edge_b;
}

// 把两条外侧长边各自按装甲板的“下”方向排成上、下两点，再拼成
// Armor 合同要求的顺序：左上、右上、右下、左下。
std::array<cv::Point2f, 4> order_quad(std::array<cv::Point2f, 2> left,
                                      std::array<cv::Point2f, 2> right,
                                      const cv::Point2f& axis) {
  cv::Point2f down(-axis.y, axis.x);
  if (down.y < 0.0f) down = -down;

  if (left[0].dot(down) > left[1].dot(down)) {
    std::swap(left[0], left[1]);
  }
  if (right[0].dot(down) > right[1].dot(down)) {
    std::swap(right[0], right[1]);
  }

  return {left[0], right[0], right[1], left[1]};
}

// 返回 <=0 表示两条灯条不能组成装甲板；分数越大越可信。
double pair_score(const LightBar& left, const LightBar& right) {
  const double h1 = left.rect.height;
  const double h2 = right.rect.height;
  const double hmax = std::max(h1, h2);
  const double hmin = std::min(h1, h2);
  if (hmax <= 0.0) return -1.0;

  const double height_ratio = hmin / hmax;
  if (height_ratio < 0.6) return -1.0;

  // 同一块装甲的两条灯条亮度应该接近。背景里一组一明一暗的灯（比值约
  // 0.49）会被这条挡掉；远处两条灯条一起变暗时比值仍然接近 1。
  const double bmax = std::max(left.brightness, right.brightness);
  const double bmin = std::min(left.brightness, right.brightness);
  if (bmax <= 1.0 || bmin / bmax < 0.55) return -1.0;

  const double cy1 = left.rect.y + h1 / 2.0;
  const double cy2 = right.rect.y + h2 / 2.0;
  const double dy = std::abs(cy1 - cy2);
  if (dy > 0.45 * hmax) return -1.0;

  const double gap = right.rect.x - (left.rect.x + left.rect.width);
  if (gap <= 0.0) return -1.0;
  const double gap_ratio = gap / hmax;
  if (gap_ratio < 0.8 || gap_ratio > 2.8) return -1.0;

  double angle_diff = std::abs(left.angle - right.angle);
  if (angle_diff > 90.0) angle_diff = 180.0 - angle_diff;
  if (angle_diff > 20.0) return -1.0;

  return height_ratio + (1.0 - dy / hmax) +
         0.2 * (1.0 - std::abs(gap_ratio - 2.0) / 2.0) +
         0.8 * (1.0 - angle_diff / 20.0);
}

}  // namespace

// 第三讲：装甲板检测
//
// 输入：不可修改的 CV_8UC3 BGR 图像。
// 输出：Armor 列表；角点顺序为左上、右上、右下、左下，单位为像素。
// 实现：颜色门限 + 灯条 + 配对 + 旋转矩形外侧长边。
std::vector<Armor> lesson03_detection(const cv::Mat& image) {
  std::vector<Armor> armors;
  if (image.empty()) return armors;

  cv::Mat gray;
  cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

  // 阈值 150 只在 3 m 左右够用：离得远时灯条只占几个像素，抗锯齿和
  // 光照衰减会把灰度峰值压到 130~140。120 能覆盖这些暗灯条，同时
  // 靠后面的形状、面积和宽高比把背景亮块筛掉。
  cv::Mat binary;
  cv::threshold(gray, binary, 120, 255, cv::THRESH_BINARY);

  // 膨胀 3x3：远距离灯条只有 2~3 px 宽，轮廓容易断成几段，面积也被
  // contourArea 算得很小。先膨胀把灯条连成一条，再提取轮廓。
  cv::dilate(binary, binary,
             cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL,
                   cv::CHAIN_APPROX_SIMPLE);

  // 1. 找出所有竖直细长的亮色灯条，并保存旋转矩形的四个角点。
  std::vector<LightBar> bars;
  for (const auto& contour : contours) {
    const cv::Rect box = cv::boundingRect(contour);
    const double area = cv::contourArea(contour);
    // 远距离灯条很小，面积下限从 30 降到 20、高度从 10 降到 8；
    // 宽高比仍然要求 >= 2，避免把方形亮块当成灯条。
    if (area < 20.0 || area > 5000.0) continue;
    if (box.width < 2 || box.height < 8) continue;
    if (static_cast<double>(box.height) / box.width < 2.0) continue;

    // 颜色门限：训练场景里目标灯条是蓝/青色（B、G 高，R 低），背景里的
    // 红色/橙色灯条（R 明显高于 B、G）不参与配对，避免它们拼成假装甲板。
    // 如果用这套代码打红方，需要把这条规则反过来或去掉。
    const cv::Scalar mean_bgr = cv::mean(image(box));
    if (mean_bgr[2] > mean_bgr[0] + 40.0 &&
        mean_bgr[2] > mean_bgr[1] + 40.0) {
      continue;
    }

    const cv::RotatedRect rotated = cv::minAreaRect(contour);
    std::array<cv::Point2f, 4> quad;
    rotated.points(quad.data());
    const double brightness = cv::mean(gray(box))[0];
    bars.push_back(
        LightBar{box, rotated, quad, long_edge_angle(rotated), brightness});
  }

  // 2. 两两尝试配对，保留所有通过几何检查的组合。
  struct Pair {
    std::size_t left;
    std::size_t right;
    double score;
  };
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i < bars.size(); ++i) {
    for (std::size_t j = i + 1; j < bars.size(); ++j) {
      const bool i_is_left = bars[i].rect.x <= bars[j].rect.x;
      const std::size_t left = i_is_left ? i : j;
      const std::size_t right = i_is_left ? j : i;
      const double score = pair_score(bars[left], bars[right]);
      if (score > 0.0) pairs.push_back(Pair{left, right, score});
    }
  }

  // 3. 按分数从高到低贪心配对，一条灯条只能属于一块装甲板。
  std::sort(pairs.begin(), pairs.end(),
            [](const Pair& a, const Pair& b) { return a.score > b.score; });

  std::vector<bool> used(bars.size(), false);
  for (const auto& pair : pairs) {
    if (used[pair.left] || used[pair.right]) continue;
    used[pair.left] = true;
    used[pair.right] = true;

    const LightBar& left_bar = bars[pair.left];
    const LightBar& right_bar = bars[pair.right];

    cv::Point2f axis = right_bar.rotated.center - left_bar.rotated.center;
    const float length = std::hypot(axis.x, axis.y);
    if (length < 1e-3f) continue;
    axis *= 1.0f / length;

    // 每条灯条取朝外的那条长边；返回的两个端点就是装甲板这一侧的上下角。
    const auto left_outer =
        outer_long_edge(left_bar, right_bar.rotated.center);
    const auto right_outer =
        outer_long_edge(right_bar, left_bar.rotated.center);

    Armor armor;
    armor.corners = order_quad(left_outer, right_outer, axis);

    const double armor_width =
        0.5 * (cv::norm(armor.corners[0] - armor.corners[1]) +
               cv::norm(armor.corners[3] - armor.corners[2]));
    const double armor_height =
        0.5 * (cv::norm(armor.corners[0] - armor.corners[3]) +
               cv::norm(armor.corners[1] - armor.corners[2]));
    // 小装甲宽高比约 2.45，大装甲约 4；阈值降低后场景里一些方形亮块
    // （宽高比约 1.2）也能通过配对评分。低于 1.5 的“装甲板”按侧视
    // 处理：pnp 也不可靠，不如不输出。
    if (armor_height < 1e-3 || armor_width / armor_height < 1.5) continue;
    armor.large_armor =
        armor_height > 1e-3 && armor_width / armor_height > 2.5;
    armor.class_id = -1;  // 传统视觉不做数字识别。
    armor.confidence = 1.0;

    // 训练场景的地面靶车始终在画面下半部（瞄准时约在 57% 高度处）。
    // 右上角高塔（能量机关/哨站）旋转时，它的灯条也会配成假装甲板，
    // 中心落在画面上半部。先只保留画面下半部的候选，避免跟踪器锁到塔上。
    // 以后要专门识别能量机关时，把这个门限改成可配置或去掉。
    float center_y = 0.0f;
    for (const auto& corner : armor.corners) center_y += corner.y;
    center_y *= 0.25f;
    // 云台仰角较高时目标会落在画面上半部；0.40 会把真实的平移靶一起滤掉。
    // 0.30 仍能滤掉顶部能量机关/哨塔的误检，同时保留 y≈0.40 高度的靶车。
    if (center_y < 0.30f * static_cast<float>(image.rows)) continue;

    armors.push_back(armor);
  }

  return armors;
}
}  // namespace training
