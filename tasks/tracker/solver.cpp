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

  // 手眼标定外参: 相机 → 云台
  if (yaml["R_camera2gimbal"]) {
    auto R_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
    R_camera2gimbal_ << R_data[0], R_data[1], R_data[2],
                        R_data[3], R_data[4], R_data[5],
                        R_data[6], R_data[7], R_data[8];
  }
  if (yaml["t_camera2gimbal"]) {
    auto t_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
    t_camera2gimbal_ << t_data[0], t_data[1], t_data[2];
  }

  // 激光接收器3D点: 左上→右上→右下→左下（外接矩形 7×5cm）
  small_receiver_pts_ = {
    cv::Point3f(-kHalfW, -kHalfH, 0),   // 左上
    cv::Point3f( kHalfW, -kHalfH, 0),   // 右上
    cv::Point3f( kHalfW,  kHalfH, 0),   // 右下
    cv::Point3f(-kHalfW,  kHalfH, 0),   // 左下
  };

  tools::logger()->info("[Solver] Initialized. fx={:.1f}, fy={:.1f}, "
                        "extrinsic: yaw={:.1f}deg pitch={:.1f}deg",
                        cm[0], cm[4],
                        std::atan2(R_camera2gimbal_(1,0), R_camera2gimbal_(0,0)) * 57.3,
                        std::asin(-R_camera2gimbal_(2,0)) * 57.3);
}

void Solver::solve(Receiver & receiver) const
{
  if (receiver.points.size() != 4) {
    tools::logger()->warn("[Solver] Receiver has {} points, expected 4", receiver.points.size());
    return;
  }

  // PnP: 接收器在相机坐标系下的位姿
  cv::Mat rvec, tvec;
  bool success = cv::solvePnP(
    small_receiver_pts_, receiver.points,
    camera_matrix_, distort_coeffs_,
    rvec, tvec, false, cv::SOLVEPNP_IPPE);

  if (!success) {
    tools::logger()->warn("[Solver] solvePnP failed");
    return;
  }

  // PnP 结果: 接收器在相机坐标系下的位置
  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);

  // 存储原始相机坐标（闭环控制用）
  receiver.xyz_in_camera = xyz_in_camera;

  // PnP 结果: 接收器在相机坐标系下的旋转
  cv::Mat rot_mat;
  cv::Rodrigues(rvec, rot_mat);
  Eigen::Matrix3d R_receiver2camera;
  cv::cv2eigen(rot_mat, R_receiver2camera);

  // 手眼标定外参变换: 相机坐标系 → 云台坐标系
  receiver.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;

  // 旋转变换: R_receiver2gimbal = R_camera2gimbal * R_receiver2camera
  Eigen::Matrix3d R_receiver2gimbal = R_camera2gimbal_ * R_receiver2camera;
  Eigen::Vector3d ypr = R_receiver2gimbal.eulerAngles(2, 1, 0);  // ZYX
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
