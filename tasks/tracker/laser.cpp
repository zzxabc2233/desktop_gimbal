#include "laser.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace tracker
{

// =============================================================================
// 构造函数
// =============================================================================

LaserController::LaserController(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);

  if (yaml["laser_offset_x"] && yaml["laser_offset_y"] && yaml["laser_offset_z"]) {
    t_laser2gimbal_ = Eigen::Vector3d(
      yaml["laser_offset_x"].as<double>(), yaml["laser_offset_y"].as<double>(),
      yaml["laser_offset_z"].as<double>());
  } else {
    t_laser2gimbal_ = Eigen::Vector3d(0.04, 0.0, 0.02);
    tools::logger()->warn("[Laser] No offset in config, using default: [{:.3f}, {:.3f}, {:.3f}]",
      t_laser2gimbal_.x(), t_laser2gimbal_.y(), t_laser2gimbal_.z());
  }

  fire_tolerance_ = yaml["laser_fire_tolerance"]
    ? yaml["laser_fire_tolerance"].as<double>() * CV_PI / 180.0
    : 2.0 * CV_PI / 180.0;

  min_distance_ = yaml["laser_min_distance"] ? yaml["laser_min_distance"].as<double>() : 0.5;
  max_distance_ = yaml["laser_max_distance"] ? yaml["laser_max_distance"].as<double>() : 10.0;
  cooldown_ms_ = yaml["laser_cooldown_ms"] ? yaml["laser_cooldown_ms"].as<int>() : 100;

  if (yaml["laser_com_port"]) {
    com_port_ = yaml["laser_com_port"].as<std::string>();
    try {
      serial_ = std::make_unique<serial::Serial>();
      serial_->setPort(com_port_);
      serial_->setBaudrate(115200);
      serial_->open();
      has_serial_ = true;
      tools::logger()->info("[Laser] Serial opened on {}", com_port_);
    } catch (const std::exception & e) {
      has_serial_ = false;
      tools::logger()->warn("[Laser] Cannot open {}: {}. Running virtual mode.", com_port_, e.what());
    }
  } else {
    has_serial_ = false;
    tools::logger()->info("[Laser] No com_port in config. Running virtual mode.");
  }
}

LaserController::LaserController(
  const Eigen::Vector3d & laser_offset, double fire_tolerance, double min_distance,
  double max_distance)
: t_laser2gimbal_(laser_offset),
  fire_tolerance_(fire_tolerance),
  min_distance_(min_distance),
  max_distance_(max_distance),
  cooldown_ms_(100),
  has_serial_(false)
{
  tools::logger()->info("[Laser] Initialized virtual mode.");
}

LaserController::~LaserController()
{
  if (firing_) set_fire(false);
  if (has_serial_ && serial_->isOpen()) serial_->close();
}

// =============================================================================
// 核心接口
// =============================================================================

LaserAimResult LaserController::compute_aim(
  const Receiver & receiver, double current_gimbal_yaw, double current_gimbal_pitch) const
{
  LaserAimResult result{};

  Eigen::Vector3d xyz_from_laser = receiver.xyz_in_gimbal - t_laser2gimbal_;

  result.distance = xyz_from_laser.norm();
  result.in_range = (result.distance >= min_distance_ && result.distance <= max_distance_);

  Eigen::Vector2d aim_yp = xyz_to_yaw_pitch(xyz_from_laser);
  result.target_yaw = aim_yp.x();
  result.target_pitch = aim_yp.y();

  result.yaw_error = tools::limit_rad(result.target_yaw - current_gimbal_yaw);
  result.pitch_error = tools::limit_rad(result.target_pitch - current_gimbal_pitch);

  result.in_tolerance = (std::abs(result.yaw_error) < fire_tolerance_)
                     && (std::abs(result.pitch_error) < fire_tolerance_);

  return result;
}

LaserAimResult LaserController::compute_aim_from_target(
  const Target & target, double current_gimbal_yaw, double current_gimbal_pitch) const
{
  LaserAimResult result{};

  // EKF 状态: [x, vx, y, vy, z, vz]
  Eigen::VectorXd x = target.ekf_x();
  if (x.size() < 6) return result;  // EKF 未初始化或状态异常

  Eigen::Vector3d xyz_world(x(0), x(2), x(4));
  Eigen::Vector3d xyz_from_laser = xyz_world - t_laser2gimbal_;

  result.distance = xyz_from_laser.norm();
  result.in_range = (result.distance >= min_distance_ && result.distance <= max_distance_);

  Eigen::Vector2d aim_yp = xyz_to_yaw_pitch(xyz_from_laser);
  result.target_yaw = aim_yp.x();
  result.target_pitch = aim_yp.y();

  result.yaw_error = tools::limit_rad(result.target_yaw - current_gimbal_yaw);
  result.pitch_error = tools::limit_rad(result.target_pitch - current_gimbal_pitch);
  result.in_tolerance = (std::abs(result.yaw_error) < fire_tolerance_)
                     && (std::abs(result.pitch_error) < fire_tolerance_);

  return result;
}

bool LaserController::update_fire_decision(
  const LaserAimResult & aim, const Target & target, const std::string & tracker_state)
{
  // 安全检查：逐条短路，不满足则关激光
  if (tracker_state != "TRACKING") {
    if (firing_) set_fire(false);
    return false;
  }

  if (!target.converged()) {
    if (firing_) set_fire(false);
    return false;
  }

  if (!aim.in_range) {
    if (firing_) set_fire(false);
    return false;
  }

  if (!aim.in_tolerance) {
    if (firing_) set_fire(false);
    return false;
  }

  // 冷却时间检查
  auto now = std::chrono::steady_clock::now();
  auto elapsed =
    std::chrono::duration_cast<std::chrono::milliseconds>(now - last_fire_time_).count();
  if (elapsed < cooldown_ms_) return firing_;

  set_fire(true);
  last_fire_time_ = now;
  return true;
}

// =============================================================================
// 硬件控制
// =============================================================================

void LaserController::set_fire(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (enable == firing_) return;
  firing_ = enable;
  send_serial_command(enable);
  tools::logger()->debug("[Laser] {}", enable ? "ON" : "OFF");
}

void LaserController::emergency_stop()
{
  set_fire(false);
  tools::logger()->warn("[Laser] EMERGENCY STOP");
}

// =============================================================================
// 内部方法
// =============================================================================

Eigen::Vector2d LaserController::xyz_to_yaw_pitch(const Eigen::Vector3d & xyz)
{
  double yaw = std::atan2(xyz.y(), xyz.x());
  double pitch = -std::atan2(xyz.z(), std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y()));
  return {yaw, pitch};
}

void LaserController::send_serial_command(bool enable)
{
  if (!has_serial_) return;
  try {
    std::string cmd = enable ? "L1\n" : "L0\n";
    serial_->write(cmd);
  } catch (const std::exception & e) {
    tools::logger()->warn("[Laser] Serial write failed: {}", e.what());
  }
}

// =============================================================================
// 可视化
// =============================================================================

void LaserController::draw_aim_point(
  cv::Mat & img, const LaserAimResult & aim, const Receiver & receiver) const
{
  if (receiver.points.size() < 4) return;  // 无有效检测时跳过绘制

  cv::Point2f center_img = receiver.center;
  cv::Scalar color = firing_ ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255);
  int thickness = firing_ ? 3 : 2;
  int cross = 15;

  cv::line(img, cv::Point(center_img.x - cross, center_img.y),
           cv::Point(center_img.x + cross, center_img.y), color, thickness);
  cv::line(img, cv::Point(center_img.x, center_img.y - cross),
           cv::Point(center_img.x, center_img.y + cross), color, thickness);

  int r = std::max(static_cast<int>(cv::norm(receiver.points[0] - receiver.points[2]) * 0.15), 5);
  cv::circle(img, center_img, r, color, thickness);
  if (firing_) cv::circle(img, center_img, r / 2, cv::Scalar(0, 255, 0), -1);

  cv::putText(img, cv::format("%.1fm", aim.distance), center_img + cv::Point2f(15, -15),
              cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
}

void LaserController::draw_status(cv::Mat & img, const LaserAimResult & aim) const
{
  int x0 = 10, y = 60;
  auto put = [&](const std::string & text, const cv::Scalar & c = cv::Scalar(255, 255, 255)) {
    cv::putText(img, text, cv::Point(x0, y), cv::FONT_HERSHEY_SIMPLEX, 0.6, c, 2);
    y += 22;
  };

  cv::Scalar green(0, 255, 0), orange(0, 165, 255), red(0, 0, 255), white(255, 255, 255);

  put(firing_ ? "LASER: ON" : "LASER: OFF", firing_ ? green : white);
  put(cv::format("Yaw Err: %+.2f deg", aim.yaw_error * 180.0 / CV_PI),
      aim.in_tolerance ? green : orange);
  put(cv::format("Pitch Err: %+.2f deg", aim.pitch_error * 180.0 / CV_PI),
      std::abs(aim.pitch_error) < fire_tolerance_ ? green : orange);
  put(cv::format("Dist: %.2f m", aim.distance), aim.in_range ? green : red);
}

}  // namespace tracker
