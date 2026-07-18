#ifndef TRACKER__TARGET_HPP
#define TRACKER__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <deque>
#include <vector>

#include "receiver.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace tracker
{

/// @brief 追踪目标
///
/// 使用 EKF 对激光接收器在云台坐标系下的3D位置和速度进行滤波估计。
/// 状态向量: [x, vx, y, vy, z, vz]  (6维)
/// 观测向量: [x, y, z]  (PnP解算的3D位置)
class Target
{
public:
  Target() = default;

  /// @brief 用首次检测初始化目标
  Target(const Receiver & receiver, std::chrono::steady_clock::time_point t, double dt);

  /// @brief EKF 预测 (到当前时间)
  void predict(std::chrono::steady_clock::time_point t);

  /// @brief EKF 更新 (融合新观测)
  void update(const Receiver & receiver);

  /// @brief 无观测时仅预测
  void predict_only(std::chrono::steady_clock::time_point t);

  // ---- 状态查询 ----
  Eigen::VectorXd ekf_x() const { return ekf_.x; }
  const tools::ExtendedKalmanFilter & ekf() const { return ekf_; }

  /// @brief EKF 是否收敛 (协方差迹小于阈值)
  bool converged() const;

  /// @brief 距离上一次更新的时间 (s)
  double time_since_update(std::chrono::steady_clock::time_point t) const;

  int update_count() const { return update_count_; }

  // 目标运动平滑值 (用于云台控制)
  Eigen::Vector3d filtered_xyz() const { return filtered_xyz_; }

private:
  tools::ExtendedKalmanFilter ekf_;

  // EKF 噪声矩阵（构造时设置，predict/update 时复用）
  Eigen::MatrixXd Q_;   // 过程噪声
  Eigen::MatrixXd R_;   // 观测噪声

  std::chrono::steady_clock::time_point t_;

  int update_count_ = 0;
  bool converged_ = false;

  Eigen::Vector3d filtered_xyz_{Eigen::Vector3d::Zero()};
};

}  // namespace tracker

#endif  // TRACKER__TARGET_HPP
