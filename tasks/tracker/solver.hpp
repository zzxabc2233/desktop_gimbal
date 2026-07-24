#ifndef TRACKER__SOLVER_HPP
#define TRACKER__SOLVER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <string>

#include "receiver.hpp"

namespace tracker
{

/// @brief PnP 解算器
///
/// 将激光接收器的4个图像关键点通过 solvePnP 转换为相机坐标系下的3D位姿，
/// 再通过手眼标定外参 R_camera2gimbal / t_camera2gimbal 变换到云台坐标系。
/// 激光接收器物理尺寸: 哑铃型, 长 7cm × 最大直径 5cm
class Solver
{
public:
  /// @param config_path YAML 配置文件路径
  ///   需包含: camera_matrix (3×3), distort_coeffs (1×5),
  ///           R_camera2gimbal (3×3), t_camera2gimbal (3×1)
  explicit Solver(const std::string & config_path);

  /// @brief PnP 解算单个激光接收器
  /// @param receiver 激光接收器（输入4个图像关键点，输出 xyz_in_gimbal / ypr_in_gimbal）
  void solve(Receiver & receiver) const;

  /// @brief 将世界坐标点投影到图像平面
  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & world_pts) const;

  /// @brief 相机内参
  const cv::Mat & camera_matrix() const { return camera_matrix_; }

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;

  // 手眼标定外参: 相机 → 云台
  Eigen::Matrix3d R_camera2gimbal_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_camera2gimbal_{Eigen::Vector3d::Zero()};

  // 激光接收器4角在激光接收器坐标系下的3D坐标 (half-size)
  // 顺序: 左上→右上→右下→左下  (与 YOLO keypoints 顺序一致)
  // 哑铃型外接矩形: 长 7cm × 最大直径 5cm
  static constexpr double kHalfW = 0.025;   //  5/2 cm → m
  static constexpr double kHalfH = 0.035;   //  7/2 cm → m

  std::vector<cv::Point3f> small_receiver_pts_;   // 小激光接收器3D点
};

}  // namespace tracker

#endif  // TRACKER__SOLVER_HPP
