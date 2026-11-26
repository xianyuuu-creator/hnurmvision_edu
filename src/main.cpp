#include "lessons.hpp"
#include "io_context.hpp"
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <csignal>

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

      const auto target = training::lesson04_tracking(
          armors, input->timestamp, input->imu_q, calibration, tracking);
      if (target)
        command = training::lesson05_aiming(*target, input->timestamp, input->bullet_speed);
    }
    if (interrupted) break;
    devices.write(command);

    if (input && devices.config.display) {
      cv::imshow("RoboMaster training", input->image);
      const int key = cv::waitKey(1);
      if (key == 27 || key == 'q') break;
    }
  }

  devices.close();
}
