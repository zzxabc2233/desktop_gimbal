#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include "tools/logger.hpp"

namespace tracker
{

Solver::Solver(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);

  // 相机内参
  auto cm = yaml["camera_matrix"].as<std::vector<double>>();
  camera_matrix_ = (cv::Mat_<double>(3, 3) << cm[0], cm[1], cm[2],
                                                  cm[3], cm[4], cm[5],
                                                  cm[6], cm[7], cm[8]);

  // 畸变系数
  auto dc = yaml["distort_coeffs"].as<std::vector<double>>();
  distort_coeffs_ = (cv::Mat_<double>(1, 5) << dc[0], dc[1], dc[2], dc[3], dc[4]);

  // 小激光接收器3D点: 左上→右上→右下→左下
  small_receiver_pts_ = {
    cv::Point3f(-kSmallHalfW, -kSmallHalfH, 0),   // 左上
    cv::Point3f( kSmallHalfW, -kSmallHalfH, 0),   // 右上
    cv::Point3f( kSmallHalfW,  kSmallHalfH, 0),   // 右下
    cv::Point3f(-kSmallHalfW,  kSmallHalfH, 0),   // 左下
  };

  tools::logger()->info("[Solver] Initialized. fx={:.1f}, fy={:.1f}",
                        cm[0], cm[4]);
}

void Solver::solve(Receiver & receiver) const
{
  if (receiver.points.size() != 4) {
    tools::logger()->warn("[Solver] Receiver has {} points, expected 4", receiver.points.size());
    return;
  }

  cv::Mat rvec, tvec;
  bool success = cv::solvePnP(
    small_receiver_pts_, receiver.points,
    camera_matrix_, distort_coeffs_,
    rvec, tvec, false, cv::SOLVEPNP_IPPE);

  if (!success) {
    tools::logger()->warn("[Solver] solvePnP failed");
    return;
  }

  // tvec 就是激光接收器中心在相机坐标系下的位置
  cv::cv2eigen(tvec, receiver.xyz_in_gimbal);  // 相机≈云台 (无手眼标定时)

  // 旋转向量 → yaw/pitch/roll
  cv::Mat rot_mat;
  cv::Rodrigues(rvec, rot_mat);
  Eigen::Matrix3d R;
  cv::cv2eigen(rot_mat, R);
  Eigen::Vector3d ypr = R.eulerAngles(2, 1, 0);  // ZYX
  receiver.ypr_in_gimbal = ypr;
}

std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & world_pts) const
{
  std::vector<cv::Point2f> img_pts;
  // 简化为正交投影（需要完整外参时使用 PnP 逆运算）
  for (const auto & wp : world_pts) {
    double u = camera_matrix_.at<double>(0, 0) * wp.x / wp.z + camera_matrix_.at<double>(0, 2);
    double v = camera_matrix_.at<double>(1, 1) * wp.y / wp.z + camera_matrix_.at<double>(1, 2);
    img_pts.emplace_back(u, v);
  }
  return img_pts;
}

}  // namespace tracker
