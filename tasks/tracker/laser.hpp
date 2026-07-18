#ifndef TRACKER__LASER_HPP
#define TRACKER__LASER_HPP

#include <Eigen/Dense>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>

#include "serial/serial.h"
#include "tasks/tracker/receiver.hpp"
#include "tasks/tracker/target.hpp"

namespace tracker
{

/// @brief 激光瞄准结果
struct LaserAimResult
{
  double target_yaw;     // 激光指向目标所需 yaw 角度 (rad, gimbal frame)
  double target_pitch;   // 激光指向目标所需 pitch 角度 (rad, gimbal frame)
  double yaw_error;      // 当前云台 yaw 与目标 yaw 的误差 (rad)
  double pitch_error;    // 当前云台 pitch 与目标 pitch 的误差 (rad)
  double distance;       // 激光到目标距离 (m)
  bool in_tolerance;     // 误差是否在容差内
  bool in_range;         // 距离是否在有效范围内

  double total_error() const { return std::sqrt(yaw_error * yaw_error + pitch_error * pitch_error); }
};

/// @brief 激光控制器
///
/// 通过激光接收器中心的3D坐标（Solver::solve 计算出的 xyz_in_gimbal）计算
/// 激光瞄准所需的云台偏转角度。具备安全逻辑：仅当目标跟踪稳定、
/// EKF已收敛、瞄准误差小于阈值且目标在有效距离内时才允许点亮激光。
///
/// 激光通过独立串口控制（简单协议 L1/L0），无串口时自动降级为
/// 虚拟模式——所有计算和可视化正常，仅不控制硬件。
class LaserController
{
public:
  /// @param config_path YAML 配置文件路径
  ///
  /// 配置文件可包含：
  ///   laser_com_port: "/dev/laser"    激光串口（可选，无则虚拟模式）
  ///   laser_offset_x: 0.04            激光x偏移(m), 前向为正
  ///   laser_offset_y: 0.0             y偏移, 左为正
  ///   laser_offset_z: 0.02            z偏移, 上为正
  ///   laser_fire_tolerance: 2.0       发射容差(degree)
  ///   laser_min_distance: 0.5         最小有效距离(m)
  ///   laser_max_distance: 10.0        最大有效距离(m)
  ///   laser_cooldown_ms: 100          冷却时间(ms)
  explicit LaserController(const std::string & config_path);

  /// @brief 不使用配置文件的构造函数（虚拟模式）
  LaserController(
    const Eigen::Vector3d & laser_offset, double fire_tolerance, double min_distance,
    double max_distance);

  ~LaserController();

  // ---- 核心接口 ----

  /// @brief 基于单帧激光接收器PnP结果计算激光瞄准
  LaserAimResult compute_aim(
    const Receiver & receiver, double current_gimbal_yaw, double current_gimbal_pitch) const;

  /// @brief 基于EKF预测状态计算激光瞄准（更平滑）
  LaserAimResult compute_aim_from_target(
    const Target & target, double current_gimbal_yaw, double current_gimbal_pitch) const;

  /// @brief 更新激光发射决策（安全检查）
  ///
  /// 条件：tracking + EKF收敛 + 距离有效 + 误差<tolerance + 冷却时间已过
  bool update_fire_decision(
    const LaserAimResult & aim, const Target & target, const std::string & tracker_state);

  /// @brief 直接控制激光开关（调试用，跳过安全检查）
  void set_fire(bool enable);

  /// @brief 紧急停止
  void emergency_stop();

  // ---- 状态查询 ----
  bool is_firing() const { return firing_; }

  void set_laser_offset(const Eigen::Vector3d & offset) { t_laser2gimbal_ = offset; }
  void set_fire_tolerance(double tolerance) { fire_tolerance_ = tolerance; }

  // ---- 可视化 ----
  void draw_aim_point(cv::Mat & img, const LaserAimResult & aim, const Receiver & receiver) const;
  void draw_status(cv::Mat & img, const LaserAimResult & aim) const;

private:
  Eigen::Vector3d t_laser2gimbal_;  // 激光偏移 (m)
  double fire_tolerance_;           // 容差 (rad)
  double min_distance_;             // 最小距离 (m)
  double max_distance_;             // 最大距离 (m)
  int cooldown_ms_;                 // 冷却时间 (ms)

  std::unique_ptr<serial::Serial> serial_;
  std::string com_port_;
  bool has_serial_;

  std::atomic<bool> firing_{false};
  std::chrono::steady_clock::time_point last_fire_time_;
  mutable std::mutex mutex_;

  static Eigen::Vector2d xyz_to_yaw_pitch(const Eigen::Vector3d & xyz);

  void send_serial_command(bool enable);
};

}  // namespace tracker

#endif  // TRACKER__LASER_HPP
