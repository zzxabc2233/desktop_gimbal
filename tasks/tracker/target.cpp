#include "target.hpp"

#include <cmath>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace tracker
{

Target::Target(const Receiver & receiver, std::chrono::steady_clock::time_point t, double dt)
    : t_(t)
{
  // 状态: [x, vx, y, vy, z, vz] — 相机坐标系
  Eigen::VectorXd x0(6);
  x0 << receiver.xyz_in_camera.x(), 0.0,
        receiver.xyz_in_camera.y(), 0.0,
        receiver.xyz_in_camera.z(), 0.0;

  // 初始协方差: 位置 ~0.01m², 速度 ~1.0 (m/s)²
  Eigen::MatrixXd P0 = Eigen::MatrixXd::Zero(6, 6);
  P0.diagonal() << 0.01, 1.0, 0.01, 1.0, 0.01, 1.0;

  // 过程噪声 (CV模型)
  Q_ = Eigen::MatrixXd::Identity(6, 6) * 0.01;

  // 观测噪声 — PnP 解算精度约 1~3cm
  R_ = Eigen::MatrixXd::Identity(3, 3) * 0.01;  // 1cm²

  ekf_ = tools::ExtendedKalmanFilter(x0, P0);
  filtered_xyz_ = receiver.xyz_in_camera;

  tools::logger()->info("[Target] Initialized at ({:.3f}, {:.3f}, {:.3f})",
                        x0(0), x0(1), x0(2));
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  double dt = tools::delta_time(t_, t);
  if (dt <= 0) return;
  t_ = t;

  // CV模型状态转移: F = [1 dt; 0 1] ⊗ I₃
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(6, 6);
  F(0, 1) = dt;
  F(2, 3) = dt;
  F(4, 5) = dt;

  ekf_.predict(F, Q_);
}

void Target::update(const Receiver & receiver)
{
  Eigen::Vector3d z = receiver.xyz_in_camera;

  // 观测矩阵: 直接观测位置
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, 6);
  H(0, 0) = 1.0;
  H(1, 2) = 1.0;
  H(2, 4) = 1.0;

  ekf_.update(z, H, R_);
  update_count_++;

  // 运动学平滑
  double alpha = 0.7;
  filtered_xyz_ = alpha * filtered_xyz_ + (1.0 - alpha) * z;

  // 收敛检查
  if (!converged_ && update_count_ > 5) {
    double trace = ekf_.P.trace();
    if (trace < 0.1) {
      converged_ = true;
      tools::logger()->info("[Target] EKF converged (trace={:.4f})", trace);
    }
  }
}

void Target::predict_only(std::chrono::steady_clock::time_point t)
{
  predict(t);
  update_count_ = 0;  // 重置计数（无观测，不算更新）
}

bool Target::converged() const
{
  return converged_ || update_count_ > 10;
}

double Target::time_since_update(std::chrono::steady_clock::time_point t) const
{
  return tools::delta_time(t_, t);
}

}  // namespace tracker
