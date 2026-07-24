/// @file test_detect.cpp
/// @brief YOLO 纯检测测试程序（不需相机/云台硬件）
///
/// 用法:
///   ./build/test_detect --video test.mp4 --model export/best.onnx
///   ./build/test_detect --camera 0 --model export/best.onnx     (USB相机)
///   ./build/test_detect --galaxy --model export/best.onnx       (大恒相机)
///   ./build/test_detect --galaxy --cv                            (大恒相机 + CV fallback 灭灯检测)
///   ./build/test_detect --galaxy --cv --exposure 20 --gain 20    (调高曝光/增益，画面更亮)
///   ./build/test_detect --image test.jpg --model export/best.onnx
///
/// 键盘:
///   R/B   切换敌方颜色
///   Q/ESC 退出
///   Space 暂停/播放

#include <opencv2/opencv.hpp>

#include <chrono>
#include <iostream>

#include "io/galaxy/galaxy.hpp"
#include "tasks/tracker/detector.hpp"

int main(int argc, char ** argv)
{
  std::string model_path = "export/best.xml";
  std::string video_path, image_path;
  int camera_id = -1;
  bool use_galaxy = false;
  bool use_cv_fallback = false;
  double exposure_ms = 20.0;
  double gain_db = 20.0;

  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--model" && i + 1 < argc) model_path = argv[++i];
    else if (arg == "--video" && i + 1 < argc) video_path = argv[++i];
    else if (arg == "--camera" && i + 1 < argc) camera_id = std::stoi(argv[++i]);
    else if (arg == "--galaxy") use_galaxy = true;
    else if (arg == "--image" && i + 1 < argc) image_path = argv[++i];
    else if (arg == "--cv") use_cv_fallback = true;
    else if (arg == "--exposure" && i + 1 < argc) exposure_ms = std::stod(argv[++i]);
    else if (arg == "--gain" && i + 1 < argc) gain_db = std::stod(argv[++i]);
  }

  cv::VideoCapture cap;
  std::unique_ptr<io::Galaxy> galaxy_camera;
  cv::Mat single_img;
  bool is_image = false;

  if (!image_path.empty()) {
    single_img = cv::imread(image_path);
    if (single_img.empty()) { std::cerr << "Cannot read image: " << image_path << std::endl; return 1; }
    is_image = true;
  } else if (use_galaxy) {
    try {
      galaxy_camera = std::make_unique<io::Galaxy>(exposure_ms, gain_db, "");
    } catch (const std::exception & e) {
      std::cerr << "Galaxy camera init failed: " << e.what() << std::endl;
      return 1;
    }
  } else if (!video_path.empty()) {
    cap.open(video_path);
  } else if (camera_id >= 0) {
    cap.open(camera_id);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
  } else {
    cap.open(0);
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
  }

  if (!is_image && !galaxy_camera && !cap.isOpened()) {
    std::cerr << "Cannot open video/camera. Use --video/--camera/--galaxy/--image" << std::endl;
    return 1;
  }

  tracker::Detector detector(model_path, 0.5f, 0.4f, 640);
  if (!detector.is_loaded()) {
    std::cerr << "Failed to load model: " << model_path << std::endl;
    return 1;
  }
  std::cout << "[Test] Model loaded: " << model_path << std::endl;

  if (use_cv_fallback) {
    detector.set_cv_fallback(true);
    std::cout << "[Test] CV fallback ENABLED (will detect dark rectangles when YOLO fails)"
              << std::endl;
  }

  tracker::Color enemy_color = tracker::Color::red;

  cv::Mat frame;
  bool running = true;
  bool pause = false;
  int frame_count = 0;
  auto t0 = std::chrono::steady_clock::now();

  while (running) {
    if (is_image) {
      frame = single_img.clone();
      running = false;
    } else if (galaxy_camera) {
      std::chrono::steady_clock::time_point ts;
      galaxy_camera->read(frame, ts);
      if (frame.empty()) break;
    } else {
      if (!pause) cap >> frame;
      if (frame.empty()) break;
    }

    auto t1 = std::chrono::steady_clock::now();
    auto receivers = detector.detect(frame);
    auto t2 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

    for (const auto & receiver : receivers) {
      cv::Scalar color_box, color_text;
      std::string color_name;
      if (receiver.color == tracker::Color::red) {
        color_box = cv::Scalar(0, 0, 255);
        color_text = cv::Scalar(0, 0, 255);
        color_name = "RED";
      } else if (receiver.color == tracker::Color::blue) {
        color_box = cv::Scalar(255, 0, 0);
        color_text = cv::Scalar(255, 0, 0);
        color_name = "BLUE";
      } else if (receiver.color == tracker::Color::purple) {
        color_box = cv::Scalar(255, 0, 255);
        color_text = cv::Scalar(255, 0, 255);
        color_name = "PURPLE";
      } else {  // black (CV fallback, 灭灯)
        color_box = cv::Scalar(80, 80, 80);
        color_text = cv::Scalar(180, 180, 180);
        color_name = "OFF";
      }

      if (receiver.color == enemy_color) {
        cv::rectangle(frame, receiver.box, color_box, 3);
      } else {
        cv::rectangle(frame, receiver.box, color_box, 1);
      }

      for (const auto & pt : receiver.points) {
        cv::circle(frame, pt, 4, cv::Scalar(0, 255, 255), -1);
      }

      cv::circle(frame, receiver.center, 5, cv::Scalar(0, 255, 0), -1);

      std::string info = cv::format("%s %.2f", color_name.c_str(), receiver.confidence);
      cv::putText(frame, info, cv::Point(receiver.box.x, receiver.box.y - 5),
                  cv::FONT_HERSHEY_SIMPLEX, 0.6, color_text, 2);
    }

    std::string enemy_str = (enemy_color == tracker::Color::red) ? "Enemy: RED" : "Enemy: BLUE";
    cv::putText(frame, enemy_str, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                (enemy_color == tracker::Color::red) ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0), 2);
    cv::putText(frame, cv::format("Detections: %zu", receivers.size()), cv::Point(10, 60),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
    cv::putText(frame, cv::format("Inference: %.1f ms", ms), cv::Point(10, 85),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);

    frame_count++;
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (elapsed > 2.0) {
      double fps = frame_count / elapsed;
      cv::putText(frame, cv::format("FPS: %.1f", fps), cv::Point(10, 110),
                  cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);
      frame_count = 0;
      t0 = std::chrono::steady_clock::now();
    }

    cv::imshow("YOLO Detection Test", frame);

    int key = cv::waitKey(pause ? 0 : 1) & 0xFF;
    switch (key) {
      case 'r':
      case 'R': enemy_color = tracker::Color::red; break;
      case 'b':
      case 'B': enemy_color = tracker::Color::blue; break;
      case ' ':
        pause = !pause;
        std::cout << "[Test] " << (pause ? "PAUSED" : "RUNNING") << std::endl;
        break;
      case 'q':
      case 'Q':
      case 27:
        running = false;
        break;
    }
  }

  cv::destroyAllWindows();
  return 0;
}
