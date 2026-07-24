#ifndef TRACKER__TRACKER_HPP
#define TRACKER__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>
#include <vector>

#include "receiver.hpp"
#include "solver.hpp"
#include "target.hpp"

namespace tracker
{

/// @brief 追踪状态机
///
/// 状态转换:
///   SEARCHING ──(检测到目标)──> TRACKING
///   TRACKING  ──(连续丢帧>N)──> LOST
///   LOST      ──(超时)───────> SEARCHING
///   LOST      ──(重新检测到)──> TRACKING
///
/// 丢失后策略: 云台保持最后已知位置 + 小范围扫描
class Tracker
{
public:
  /// @param config_path YAML 配置文件路径
  Tracker(const std::string & config_path, Solver & solver);

  enum class State { SEARCHING, TRACKING, LOST };

  State state() const { return state_; }
  std::string state_str() const;

  void set_enemy_color(Color color) { enemy_color_ = color; }
  Color enemy_color() const { return enemy_color_; }

  /// @brief 主追踪接口
  /// @param receivers 当前帧检测到的激光接收器列表
  /// @param t 时间戳
  /// @return 追踪到的目标（如果有）
  const Target * track(const std::vector<Receiver> & receivers,
                       std::chrono::steady_clock::time_point t);

  /// @brief 获取云台控制指令 (yaw, pitch 绝对目标角度, rad)
  Eigen::Vector2d gimbal_command() const;

  /// @brief 设置云台当前姿态（用于闭环角度计算）
  void set_gimbal_angles(double yaw, double pitch) {
    gimbal_yaw_ = yaw;
    gimbal_pitch_ = pitch;
  }

  /// @brief 激光瞄准结果
  double target_yaw() const { return target_yaw_; }
  double target_pitch() const { return target_pitch_; }
  Eigen::Vector3d target_xyz() const { return raw_xyz_; }

private:
  Solver & solver_;
  Color enemy_color_ = Color::red;

  State state_ = State::SEARCHING;
  Target target_;
  bool target_active_ = false;

  // 检测计数 & 丢失计数
  int detect_count_ = 0;
  int lost_count_ = 0;
  int min_detect_confirm_ = 3;     // 连续检测到N帧确认锁定
  int max_lost_frames_ = 30;       // 连续丢帧>N进入LOST
  int max_lost_timeout_ = 90;      // LOST超过N帧进入SEARCHING

  // 时间
  std::chrono::steady_clock::time_point last_t_;

  // 最后的瞄准信息
  double target_yaw_ = 0.0;
  double target_pitch_ = 0.0;
  double gimbal_yaw_ = 0.0;
  double gimbal_pitch_ = 0.0;

  // 原始 PnP 结果（不经 EKF，用于角度计算避免滞后）
  Eigen::Vector3d raw_xyz_{Eigen::Vector3d::Zero()};
  bool raw_xyz_valid_ = false;

  // P 控制器增益: cmd = gimbal + Kp * delta_camera
  // Kp < 1 可避免一次性跳太过导致 STM32 PID 过冲
  // pitch Kp=1.0 因为 delta_pitch 通常小（1~4°），需要全量驱动才能突破下位机死区
  static constexpr double kp_yaw_ = 0.6;
  static constexpr double kp_pitch_ = 1.0;

  // ---- 丢失后搜索 ----
  double search_yaw_offset_ = 0.0;
  double search_direction_ = 1.0;  // 1=右扫, -1=左扫
  double search_speed_ = 0.3;      // rad/s
  double search_range_ = 0.5;      // ±0.5 rad 扫描范围

  /// @brief 在 receivers 中找与当前目标最匹配的激光接收器
  Receiver * match_target(const std::vector<Receiver> & receivers);

  /// @brief 在 receivers 中找置信度最高的敌方激光接收器
  Receiver * find_best(const std::vector<Receiver> & receivers);

  void update_state_machine(bool detected);
};

}  // namespace tracker

#endif  // TRACKER__TRACKER_HPP
