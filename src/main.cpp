/// @file main.cpp
/// @brief 桌面小云台视觉跟踪系统 — 主程序入口
///
/// 流水线: 摄像头采集 → YOLO检测 → 目标追踪 → 云台控制 (+ 激光瞄准)
///
/// 键盘控制:
///   R/B  切换敌方颜色
///   Q/ESC 退出
///   L    开关激光
///   Space 暂停/恢复追踪

#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal.hpp"
#include "tasks/tracker/detector.hpp"
#include "tasks/tracker/laser.hpp"
#include "tasks/tracker/solver.hpp"
#include "tasks/tracker/tracker.hpp"
#include "tools/color_switcher.hpp"
#include "tools/logger.hpp"

// 全局指针用于信号处理
static io::Gimbal * g_gimbal = nullptr;
static tracker::LaserController * g_laser = nullptr;

void signal_handler(int sig)
{
  tools::logger()->warn("Signal {} received, shutting down...", sig);
  if (g_laser) g_laser->emergency_stop();
  if (g_gimbal) delete g_gimbal;
  exit(0);
}

int main(int argc, char ** argv)
{
  std::string config_path = "configs/gimbal.yaml";
  if (argc > 1) config_path = argv[1];

  tools::logger()->info("===== Desktop Gimbal Tracker =====");
  tools::logger()->info("Config: {}", config_path);

  // ---- 初始化 ----
  signal(SIGINT, signal_handler);
  signal(SIGTERM, signal_handler);

  // 1. 相机
  io::Camera camera(0, 1280, 720, 60);
  if (!camera.open()) {
    tools::logger()->error("Camera open failed!");
    return 1;
  }

  // 2. YOLO 检测器
  tracker::Detector detector("yolo11n.onnx", 0.5f, 0.4f, 640);
  if (!detector.is_loaded()) {
    tools::logger()->error("Detector load failed! Please train and export model.");
    return 1;
  }

  // 3. PnP 解算器
  tracker::Solver solver(config_path);

  // 4. 追踪器
  tracker::Tracker tracker(config_path, solver);

  // 5. 云台串口
  io::Gimbal gimbal(config_path);
  g_gimbal = &gimbal;

  // 6. 激光控制器（可选）
  tracker::LaserController laser(config_path);
  g_laser = &laser;

  // 7. 红蓝切换
  tools::ColorSwitcher color_switcher(tracker::Color::red);

  // ---- 主循环 ----
  cv::Mat frame;
  bool running = true;
  bool tracking_enabled = true;
  bool laser_enabled = true;

  auto last_time = std::chrono::steady_clock::now();
  int frame_count = 0;

  while (running) {
    auto t_start = std::chrono::steady_clock::now();

    // --- 采集 ---
    if (!camera.read(frame) || frame.empty()) {
      tools::logger()->warn("Frame read failed, retrying...");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    // --- 检测 ---
    auto armors = detector.detect(frame);

    // --- 追踪 ---
    const tracker::Target * target = nullptr;
    if (tracking_enabled) {
      target = tracker.track(armors, t_start);
    }

    // --- 云台控制 ---
    if (tracking_enabled && gimbal.is_connected()) {
      auto cmd = tracker.gimbal_command();
      gimbal.send_target(cmd.x(), cmd.y());
    }

    // --- 激光控制 ---
    if (laser_enabled && target && tracker.state() == tracker::Tracker::State::TRACKING) {
      auto aim = laser.compute_aim_from_target(
        *target, gimbal.state().yaw, gimbal.state().pitch);
      laser.update_fire_decision(aim, *target, tracker.state_str());
    }

    // --- 可视化 ---
    // 画检测框
    for (const auto & armor : armors) {
      cv::Scalar color = (armor.color == tracker::Color::red)
                           ? cv::Scalar(0, 0, 255)
                           : cv::Scalar(255, 0, 0);
      cv::rectangle(frame, armor.box, color, 2);

      // 画4个关键点
      for (const auto & pt : armor.points) {
        cv::circle(frame, pt, 3, cv::Scalar(0, 255, 255), -1);
      }

      // 信息
      std::string info = cv::format("%s %.2f",
        armor.color == tracker::Color::red ? "RED" : "BLUE", armor.confidence);
      cv::putText(frame, info, cv::Point(armor.box.x, armor.box.y - 5),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 2);
    }

    // 追踪状态
    cv::putText(frame, "State: " + tracker.state_str(), cv::Point(10, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);

    if (target) {
      auto xyz = target->filtered_xyz();
      cv::putText(frame,
        cv::format("XYZ: %.2f %.2f %.2f m", xyz.x(), xyz.y(), xyz.z()),
        cv::Point(10, 55), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);
      cv::putText(frame,
        cv::format("Yaw: %.1f  Pitch: %.1f deg",
                   tracker.target_yaw() * 180.0 / CV_PI,
                   tracker.target_pitch() * 180.0 / CV_PI),
        cv::Point(10, 75), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 2);

      // 画激光瞄准点
      if (laser_enabled) {
        auto aim = laser.compute_aim_from_target(
          *target, gimbal.state().yaw, gimbal.state().pitch);
        laser.draw_aim_point(frame, aim, tracker::Armor());  // TODO: 传实际armor
        laser.draw_status(frame, aim);
      }
    }

    // 红蓝切换指示
    color_switcher.draw_indicator(frame);

    // FPS
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - last_time).count();
    if (elapsed > 1000) {
      double fps = frame_count * 1000.0 / elapsed;
      cv::putText(frame, cv::format("FPS: %.1f", fps), cv::Point(10, 100),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
      frame_count = 0;
      last_time = std::chrono::steady_clock::now();
    }
    frame_count++;

    // --- 显示 ---
    cv::imshow("Desktop Gimbal Tracker", frame);

    // --- 键盘输入 ---
    int key = cv::waitKey(1) & 0xFF;
    if (color_switcher.handle_key(key)) {
      tracker.set_enemy_color(color_switcher.enemy_color());
    }
    switch (key) {
      case 'q':
      case 'Q':
      case 27:  // ESC
        running = false;
        break;
      case 'l':
      case 'L':
        laser_enabled = !laser_enabled;
        if (!laser_enabled) laser.emergency_stop();
        tools::logger()->info("Laser: {}", laser_enabled ? "ON" : "OFF");
        break;
      case ' ':
        tracking_enabled = !tracking_enabled;
        tools::logger()->info("Tracking: {}", tracking_enabled ? "ON" : "OFF");
        break;
      default:
        break;
    }
  }

  // ---- 清理 ----
  laser.emergency_stop();
  cv::destroyAllWindows();
  tools::logger()->info("Desktop Gimbal Tracker exited.");

  return 0;
}
