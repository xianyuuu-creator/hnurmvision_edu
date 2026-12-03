#include "lessons.hpp"
#include "io_context.hpp"
#include "pred_err_diag.hpp"
#include "recovery.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <optional>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }

const char* recovery_mode_name(training::recovery::Mode mode) {
  switch (mode) {
    case training::recovery::Mode::TRACKING: return "TRACKING";
    case training::recovery::Mode::LOST: return "LOST";
    case training::recovery::Mode::SEARCH: return "SEARCH";
    case training::recovery::Mode::REACQUIRE: return "REACQUIRE";
    case training::recovery::Mode::HOLD: return "HOLD";
  }
  return "?";
}
}

int main(int argc, char** argv) {
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  const auto config = training::load_config(argc > 1 ? argv[1] : "configs/simulation.yaml");
  const auto calibration = training::load_calibration(config);
  training::io::IoContext devices{config};
  training::TrackingState tracking;
  // 目标丢失恢复状态机：只在 lesson04 无目标输出时接管云台指令
  // （短暂保持→有界搜索→安全退化），与正常跟踪路径互斥。
  training::recovery::Controller recovery;
  // 旋转靶每发预测误差诊断（/tf 装甲板真值比对）。
  training::pred_err::Diag pred_err_diag;
  devices.open();
  pred_err_diag.init(devices.node);

  // 录屏版：训练窗口固定为 960x720 放在左上角，右侧留给仿真器。
  // 仿真器窗口保持焦点，训练窗口只作为录制画面。
  if (config.display) {
    cv::namedWindow("RoboMaster training", cv::WINDOW_NORMAL);
    cv::resizeWindow("RoboMaster training", 960, 720);
    cv::moveWindow("RoboMaster training", 10, 10);
  }

  // 占空比统计：FIRE 消息占比直接决定发/秒（仿真器 10 Hz 上限），
  // 每 100 帧打印一次，用于验证"提高占空比"的改动是否生效。
  static int stat_frames = 0;
  static int stat_target = 0;
  static int stat_control = 0;
  static int stat_fire = 0;

  // recovery 最小日志的状态变化跟踪。
  static bool last_lesson05_control = true;
  static training::recovery::Mode last_rc_mode =
      training::recovery::Mode::TRACKING;

  while (!interrupted) {
    auto input = devices.read();
    training::Command command{};
    if (input) {
      const auto armors = training::lesson03_detection(input->image);

      for (const auto& armor : armors) {
        std::vector<cv::Point> points;
        for (const auto& corner : armor.corners) {
          points.emplace_back(cvRound(corner.x), cvRound(corner.y));
        }

        // 低置信度用黄色，方便和正常检测区分。
        const cv::Scalar color = armor.confidence > 0.5
                                     ? cv::Scalar(0, 255, 0)
                                     : cv::Scalar(0, 255, 255);
        cv::polylines(input->image, points, true, color, 2);

        // 把检测输出的四个角点标出来，便于检查是否贴合装甲板。
        for (const auto& point : points) {
          cv::circle(input->image, point, 3, cv::Scalar(0, 0, 255), -1);
        }

        cv::putText(input->image,
                    cv::format("armor %.2f", armor.confidence),
                    points[0] + cv::Point(-20, -8), cv::FONT_HERSHEY_SIMPLEX,
                    0.5, color, 1, cv::LINE_AA);
      }

      // PnP 位姿：从装甲板中心画三条 7 cm 的局部坐标轴（x 红、y 绿、z 蓝）。
      if (tracking.has_pose) {
        const auto& axes = tracking.pose_axes;
        const cv::Point origin(cvRound(axes[0].x), cvRound(axes[0].y));
        cv::line(input->image, origin,
                 cv::Point(cvRound(axes[1].x), cvRound(axes[1].y)),
                 cv::Scalar(0, 0, 255), 2);
        cv::line(input->image, origin,
                 cv::Point(cvRound(axes[2].x), cvRound(axes[2].y)),
                 cv::Scalar(0, 255, 0), 2);
        cv::line(input->image, origin,
                 cv::Point(cvRound(axes[3].x), cvRound(axes[3].y)),
                 cv::Scalar(255, 0, 0), 2);
      }

      const auto target = training::lesson04_tracking(
          armors, input->timestamp, input->imu_q, calibration, tracking);
      if (target) {
        command = training::lesson05_aiming(
            *target, input->timestamp, input->bullet_speed,
            input->gimbal_yaw_rad, input->gimbal_pitch_rad);
        // 统一预测时刻：把弹道解的命中时刻/板槽位回写跟踪状态，下一帧
        // 画面预测框与该命中时刻对齐（预测框与弹道/开火同一口径）。
        if (command.has_rm_aim) {
          tracking.rm_aim_lead_s = command.rm_aim_lead_s;
          tracking.rm_aim_slot = command.rm_aim_slot;
        }
        // 有目标：正常跟踪路径负责云台指令；recovery 推进"重新捕获的
        // 连续确认"（REACQUIRE→TRACKING）。
        recovery.update(true, input->timestamp);
        // 可信锚点只在"新观测 + 有效指令"时更新：lesson05 的 fail() 返回
        // control=false 的零角度命令，不得覆盖上一次可信指向（否则目标
        // 丢失后 recovery 会把云台拉向零位）。
        if (target->fresh_observation && command.control &&
            std::isfinite(command.yaw) && std::isfinite(command.pitch)) {
          recovery.note_trusted(command.yaw, command.pitch, input->timestamp);
        }
        // lesson05 拒绝控制时的最小日志（状态变化才打印一次）。
        if (!command.control && last_lesson05_control) {
          std::cout << "[recovery] lesson05 control=false target=1 fresh="
                    << (target->fresh_observation ? 1 : 0)
                    << " anchor_kept\n";
        }
        last_lesson05_control = command.control;
      } else {
        // 无目标：恢复状态机接管指令。短暂丢失保持最后可信指向，
        // 超时后有界搜索，搜索失败安全退化——不再让云台冻结在错误方向。
        const auto& rc = recovery.update(false, input->timestamp);
        if (rc.control) {
          command.control = true;
          command.shoot = false;
          command.yaw = rc.yaw_rad;
          command.pitch = rc.pitch_rad;
          // recovery 接管指令的最小日志（模式变化才打印）。
          if (recovery.mode() != last_rc_mode) {
            std::cout << std::fixed << std::setprecision(3)
                      << "[recovery] mode=" << recovery_mode_name(recovery.mode())
                      << " control=1 yaw=" << rc.yaw_rad << "rad"
                      << " pitch=" << rc.pitch_rad << "rad target=0\n";
            last_rc_mode = recovery.mode();
          }
        }
        last_lesson05_control = false;
      }

      // 每张图只发一条命令；没有新图时不发默认 LOST，避免空闲时 ~400 Hz
      // 的 LOST_TARGET 覆盖真实命令。放在画图前，避免可视化延迟开火。
      devices.write(command);
      // 预测误差诊断：本发命中预测挂起，由 /tf 真值在命中时刻比对。
      if (command.shoot && command.has_hit_prediction) {
        pred_err_diag.add_shot(
            input->ros_image_stamp_ns +
                static_cast<std::int64_t>(command.hit_due_s * 1e9),
            command.hit_point_prediction, command.hit_slot);
      }

      ++stat_frames;
      if (target) ++stat_target;
      if (command.control) ++stat_control;
      if (command.shoot) ++stat_fire;
      if (stat_frames % 100 == 0) {
        const double total = static_cast<double>(stat_frames);
        std::cout << "[duty] frames=" << stat_frames
                  << " target=" << 100.0 * stat_target / total << "%"
                  << " control=" << 100.0 * stat_control / total << "%"
                  << " fire=" << 100.0 * stat_fire / total << "%\n";
      }

      // 250 ms 预测框：和当前检测框不同颜色，方便录屏对比。整车模式为
      // 预测板 4 个三维角点的完整透视投影（随姿态变形），中心用十字标出；
      // 有弹道解时预测时刻对齐到命中时刻（统一预测时刻）。
      if (tracking.has_prediction) {
        std::vector<cv::Point> predicted_points;
        predicted_points.reserve(tracking.predicted_corners.size());
        for (const auto& corner : tracking.predicted_corners) {
          predicted_points.emplace_back(cvRound(corner.x), cvRound(corner.y));
        }
        cv::polylines(input->image, predicted_points, true,
                      cv::Scalar(0, 165, 255), 2);
        const double label_lead =
            (tracking.rm_aim_lead_s > 0.0 &&
             std::isfinite(tracking.rm_aim_lead_s))
                ? tracking.rm_aim_lead_s
                : tracking.prediction_horizon;
        cv::putText(input->image,
                    cv::format("predicted +%.0f ms", label_lead * 1000.0),
                    predicted_points[1] + cv::Point(10, -8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
        if (tracking.has_predicted_center) {
          cv::drawMarker(input->image,
                         cv::Point(cvRound(tracking.predicted_center.x),
                                   cvRound(tracking.predicted_center.y)),
                         cv::Scalar(0, 165, 255), cv::MARKER_CROSS, 12, 2);
        }
      }

      // 整车模式三板并行预测：每块物理板在预测时刻的投影轮廓 + 物理身份
      // + 可见性。与当前观测不同样式（观测 = 绿色框 + 红角点；预测 = 各板
      // 专属颜色细框 + 身份/可见性标签）；最正对枪口的板用上面的橙色粗框
      // + 十字标出。侧对相机时轮廓天然透视缩短成接近一条线，不设最小宽度。
      {
        static const cv::Scalar kPlateColors[8] = {
            cv::Scalar(0, 165, 255),    // A 橙（与主预测框同色系）
            cv::Scalar(255, 0, 255),    // B 品红
            cv::Scalar(255, 255, 0),    // C 青
            cv::Scalar(150, 255, 0),    // D 黄绿
            cv::Scalar(200, 200, 200),  // 其余槽位灰
            cv::Scalar(200, 200, 200),
            cv::Scalar(200, 200, 200),
            cv::Scalar(200, 200, 200),
        };
        for (const auto& pp : tracking.plate_predictions) {
          if (!pp.has || pp.slot < 0) continue;
          const cv::Scalar color = kPlateColors[pp.slot % 8];
          const char* vis = "?";
          switch (pp.visibility) {
            case training::plate_geom::Visibility::VISIBLE: vis = "vis"; break;
            case training::plate_geom::Visibility::BACKFACE: vis = "back"; break;
            case training::plate_geom::Visibility::OCCLUDED: vis = "occ"; break;
            default: break;
          }
          const char label =
              pp.slot < 4 ? static_cast<char>('A' + pp.slot)
                          : static_cast<char>('0' + pp.slot);
          // 只画正面可见板的投影四边形：背面板/被遮挡板的投影角点绕向
          // 反转（板背面朝相机时的透视结果），画框会呈现"反角度"的
          // 错误观感——背面板只标投影中心 + 状态标签。
          if (pp.visibility == training::plate_geom::Visibility::VISIBLE) {
            std::vector<cv::Point> pts;
            pts.reserve(pp.corners.size());
            for (const auto& corner : pp.corners) {
              pts.emplace_back(cvRound(corner.x), cvRound(corner.y));
            }
            cv::polylines(input->image, pts, true, color, 1);
            cv::putText(input->image, cv::format("%c %s", label, vis),
                        pts[0] + cv::Point(10, -6), cv::FONT_HERSHEY_SIMPLEX,
                        0.45, color, 1, cv::LINE_AA);
          } else if (pp.has_center) {
            cv::circle(input->image,
                       cv::Point(cvRound(pp.center.x), cvRound(pp.center.y)),
                       2, color, -1);
            cv::putText(input->image, cv::format("%c %s", label, vis),
                        cv::Point(cvRound(pp.center.x) + 8,
                                  cvRound(pp.center.y) - 6),
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, color, 1,
                        cv::LINE_AA);
          }
        }
      }

      // 任务要求：预测误差显示在画面左下角。
      if (tracking.has_prediction_error) {
        cv::putText(input->image,
                    cv::format("prediction error: %.3f m",
                               tracking.last_prediction_error),
                    cv::Point(20, input->image.rows - 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
      }

      // 估计值与速度，录静止靶视频时和 TF 真值对比用。
      if (target) {
        cv::putText(
            input->image,
            cv::format("p=(%.2f, %.2f, %.2f) m", target->position.x(),
                       target->position.y(), target->position.z()),
            cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.6,
            cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        cv::putText(
            input->image,
            cv::format("v=(%.2f, %.2f, %.2f) m/s", target->velocity.x(),
                       target->velocity.y(), target->velocity.z()),
            cv::Point(20, 58), cv::FONT_HERSHEY_SIMPLEX, 0.6,
            cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
      }
      if (tracking.has_reprojection_error) {
        cv::putText(input->image,
                    cv::format("reproj=%.2f px",
                               tracking.last_reprojection_error),
                    cv::Point(20, 86), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
      }
    }
    if (interrupted) break;

    if (input && devices.config.display) {
      cv::imshow("RoboMaster training", input->image);
      const int key = cv::waitKey(1);
      // n 是变量：按 [ / ] 以 50 ms 为步长调整预测时间。
      if (key == '[') {
        tracking.prediction_horizon =
            std::clamp(tracking.prediction_horizon - 0.05, 0.05, 1.0);
      } else if (key == ']') {
        tracking.prediction_horizon =
            std::clamp(tracking.prediction_horizon + 0.05, 0.05, 1.0);
      }
      if (key == 27 || key == 'q') break;
    }
  }

  devices.close();
}
