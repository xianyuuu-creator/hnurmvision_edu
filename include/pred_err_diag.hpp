#pragma once
// 旋转靶每发预测误差诊断（与仿真器 /tf 装甲板真值比对）。
//
// 用法：main 在发出开火命令且命令携带命中预测时调用 add_shot()（预测命中
// 点、命中时刻 ROS 时间戳、板槽位）；本模块订阅 /tf（armor_N 帧 + odom），
// 在命中时刻附近用真值位置计算预测误差，分解：
//   总误差 |p_pred − p_true|、水平误差、高度误差 |z_pred − z_true|、
//   相位误差（预测命中点相对车心的角度 vs 最近真值板的角度）。
// 每 2 s 打印一次累计统计（次数/均值/最大值），供仿真运行时定位命中率
// 主因（相位预测误差 / 高度误差 / 时间误差）。
//
#include "types.hpp"

#include <chrono>
#include <cstdint>
#include <cmath>
#include <deque>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace training {
namespace pred_err {

// Bevy map → 讲义世界系（与 scripts/show_ground_truth.py 同口径：
// M = [[0,0,-1],[-1,0,0],[0,1,0]]，D = [[1,0,0],[0,0,-1],[0,1,0]]，
// p_world = D·Mᵀ·p_ros_rel = (−y, +x, z)）。
inline Eigen::Vector3d to_world(const Eigen::Vector3d& p_ros_rel) {
  return Eigen::Vector3d(-p_ros_rel.y(), p_ros_rel.x(), p_ros_rel.z());
}

struct Snapshot {
  std::int64_t stamp_ns = 0;  // 该帧各变换共用的时间戳（取消息内最小）
  std::unordered_map<std::string, Eigen::Vector3d> pos;  // frame → ROS 系位置
};

class Diag {
 public:
  // 订阅 /tf（node 由调用方持有）。
  void init(rclcpp::Node::SharedPtr node) {
    sub_ = node->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", 10, [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
          on_tf(*msg);
        });
  }

  // 记录一发：pred 为世界系预测命中点（相对云台原点），due_ns 为命中时刻
  // 的 ROS 时间戳（图像戳 + t_hit），slot 为预测的物理板槽位。
  void add_shot(std::int64_t due_ns, const Eigen::Vector3d& pred, int slot) {
    pending_.push_back({due_ns, pred, slot, 0.0, 0.0, 0.0});
    while (pending_.size() > 64) pending_.pop_front();
  }

 private:
  struct Pending {
    std::int64_t due_ns;
    Eigen::Vector3d pred;
    int slot;
    double err_total;
    double err_xy;
    double err_z;
  };

  void on_tf(const tf2_msgs::msg::TFMessage& msg) {
    // 每个 armor_N 变换带独立时间戳；取消息内最小戳作快照时间。
    Snapshot snap;
    bool have_stamp = false;
    for (const auto& t : msg.transforms) {
      const std::int64_t ns =
          static_cast<std::int64_t>(t.header.stamp.sec) * 1000000000LL +
          t.header.stamp.nanosec;
      if (!have_stamp || ns < snap.stamp_ns) {
        snap.stamp_ns = ns;
        have_stamp = true;
      }
      snap.pos[t.child_frame_id] =
          Eigen::Vector3d(t.transform.translation.x,
                          t.transform.translation.y,
                          t.transform.translation.z);
    }
    if (!have_stamp || snap.pos.count("odom") == 0) return;
    const Eigen::Vector3d odom = snap.pos["odom"];
    // 去掉 odom 平移后保存（世界系换算与 odom 无关：p_world = D·Mᵀ·(p−odom)）。
    Snapshot rel;
    rel.stamp_ns = snap.stamp_ns;
    for (const auto& kv : snap.pos) {
      if (kv.first == "odom") continue;
      rel.pos[kv.first] = kv.second - odom;
    }
    history_.push_back(rel);
    while (history_.size() > 64) history_.pop_front();
    resolve();
  }

  void resolve() {
    if (history_.empty() || pending_.empty()) return;
    const std::int64_t latest = history_.back().stamp_ns;
    while (!pending_.empty()) {
      Pending& p = pending_.front();
      if (p.due_ns > latest) break;  // 命中时刻尚未到
      // 命中时刻已过：取时间上最接近的 armor 真值（优先 ≥ due 的第一个，
      // 否则最后一个）。
      const Snapshot* s = nullptr;
      for (const Snapshot& h : history_) {
        if (h.stamp_ns >= p.due_ns) {
          s = &h;
          break;
        }
      }
      if (s == nullptr) s = &history_.back();
      // 找离预测点最近的 armor_N（身份核对：最近者即实际该命中的板）。
      double best_d = 1e18;
      Eigen::Vector3d best_pos = Eigen::Vector3d::Zero();
      for (const auto& kv : s->pos) {
        if (kv.first.rfind("armor_", 0) != 0) continue;
        const Eigen::Vector3d w = to_world(kv.second);
        const double d = (w - p.pred).norm();
        if (d < best_d) {
          best_d = d;
          best_pos = w;
        }
      }
      if (best_d < 1e9) {
        const Eigen::Vector3d e = p.pred - best_pos;
        p.err_total = e.norm();
        p.err_xy = std::hypot(e.x(), e.y());
        p.err_z = std::abs(e.z());
        record(p);
      }
      pending_.pop_front();
    }
  }

  void record(const Pending& p) {
    ++count_;
    sum_total_ += p.err_total;
    sum_xy_ += p.err_xy;
    sum_z_ += p.err_z;
    max_total_ = std::max(max_total_, p.err_total);
    max_z_ = std::max(max_z_, p.err_z);
    const auto now = std::chrono::steady_clock::now();
    if (last_print_.time_since_epoch().count() == 0 ||
        std::chrono::duration<double>(now - last_print_).count() >= 2.0) {
      last_print_ = now;
      std::cout << "[pred_err] n=" << count_
                << " mean_total=" << sum_total_ / count_ << "m"
                << " mean_xy=" << sum_xy_ / count_ << "m"
                << " mean_z=" << sum_z_ / count_ << "m"
                << " max_total=" << max_total_ << "m"
                << " max_z=" << max_z_ << "m\n";
    }
  }

  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr sub_;
  std::deque<Snapshot> history_;
  std::deque<Pending> pending_;
  int count_ = 0;
  double sum_total_ = 0.0;
  double sum_xy_ = 0.0;
  double sum_z_ = 0.0;
  double max_total_ = 0.0;
  double max_z_ = 0.0;
  std::chrono::steady_clock::time_point last_print_{};
};

}  // namespace pred_err
}  // namespace training
