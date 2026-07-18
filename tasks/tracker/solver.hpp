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
/// 将激光接收器的4个图像关键点通过 solvePnP 转换为云台坐标系下的3D位置。
/// 激光接收器物理尺寸: big=225×55mm, small=135×55mm（参考 RoboMaster 规格）
class Solver
{
public:
  /// @param config_path YAML 配置文件路径
  ///   需包含: camera_matrix (3×3), distort_coeffs (1×5)
  explicit Solver(const std::string & config_path);

  /// @brief PnP 解算单个激光接收器
  /// @param receiver 激光接收器（输入4个图像关键点，输出 xyz_in_gimbal）
  void solve(Receiver & receiver) const;

  /// @brief 将世界坐标点投影到图像平面
  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & world_pts) const;

  /// @brief 相机内参
  const cv::Mat & camera_matrix() const { return camera_matrix_; }

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;

  // 激光接收器4角在激光接收器坐标系下的3D坐标 (half-size)
  // 顺序: 左上→右上→右下→左下  (与 YOLO keypoints 顺序一致)
  // small: 135×55mm
  static constexpr double kSmallHalfW = 0.0675;   // 135/2 mm → m
  static constexpr double kSmallHalfH = 0.0275;   //  55/2 mm → m

  std::vector<cv::Point3f> small_receiver_pts_;   // 小激光接收器3D点
};

}  // namespace tracker

#endif  // TRACKER__SOLVER_HPP
