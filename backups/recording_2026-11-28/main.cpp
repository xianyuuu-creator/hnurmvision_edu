#include "lessons.hpp"
#include "io_context.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <csignal>
#include <iostream>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
}

int main(int argc, char** argv) {
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  const auto config = training::load_config(argc > 1 ? argv[1] : "configs/simulation.yaml");
  const auto calibration = training::load_calibration(config);
  training::io::IoContext devices{config};
  training::TrackingState tracking;
  devices.open();

  long frame_count = 0;
  long no_armor_count = 0;
  long no_target_count = 0;
  long no_command_count = 0;

  while (!interrupted) {
    auto input = devices.read();
    training::Command command{};
    if (input) {
      ++frame_count;
      const auto armors = training::lesson03_detection(input->image);
      if (armors.empty()) ++no_armor_count;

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
      if (!target) ++no_target_count;
      if (target)
        command = training::lesson05_aiming(*target, input->timestamp, input->bullet_speed);
      if (!command.control) ++no_command_count;

      // 每张图只发一条命令；没有新图时不要发默认 LOST。否则主循环会以 ~400 Hz
      // 发 LOST_TARGET，仿真器在下一次 Update 前很可能只看到 LOST，
      // 真实云台/开火命令被覆盖（target_angles 被清空）。放在画图前发送，
      // 避免 imshow/标注的耗时拖慢控制命令。
      devices.write(command);

      // 250 ms 预测框：和当前检测框不同颜色，方便录屏对比。
      if (tracking.has_prediction) {
        std::vector<cv::Point> predicted_points;
        predicted_points.reserve(tracking.predicted_corners.size());
        for (const auto& corner : tracking.predicted_corners) {
          predicted_points.emplace_back(cvRound(corner.x), cvRound(corner.y));
        }
        cv::polylines(input->image, predicted_points, true,
                      cv::Scalar(0, 165, 255), 2);
        cv::putText(input->image,
                    cv::format("predicted +%.0f ms",
                               tracking.prediction_horizon * 1000.0),
                    predicted_points[1] + cv::Point(10, -8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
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

      if (frame_count % 60 == 0) {
        std::cout << "[main] frames=" << frame_count
                  << " no_armors=" << no_armor_count
                  << " no_target=" << no_target_count
                  << " no_command=" << no_command_count << "\n";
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
