#ifndef TRACKER__RECEIVER_HPP
#define TRACKER__RECEIVER_HPP

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace tracker
{

/// @brief 目标颜色（红方/蓝方/被击中的紫色/灭灯黑色）
enum class Color { red, blue, purple, black };
const std::vector<std::string> COLOR_NAMES = {"red", "blue", "purple", "black"};

/// @brief 激光接收器类型
enum class ArmorType { big, small };

/// @brief 激光接收器（YOLO关键点检测结果）
///
/// YOLO-pose 输出4个关键点：(左上, 右上, 右下, 左下)
///   0 -------- 1
///   |          |
///   3 -------- 2
struct Receiver
{
  Color color;
  int class_id;
  float confidence;

  cv::Rect box;                          // 边界框
  cv::Point2f center;                    // 图像中心点
  cv::Point2f center_norm;               // 归一化坐标 (0~1)
  std::vector<cv::Point2f> points;       // 4个关键点 (左上→右上→右下→左下)

  ArmorType type = ArmorType::small;

  // ---- PnP 解算结果 ----
  Eigen::Vector3d xyz_in_camera{Eigen::Vector3d::Zero()};    // 相机坐标系 (m), 无外参变换
  Eigen::Vector3d xyz_in_gimbal{Eigen::Vector3d::Zero()};    // 云台坐标系 (m)
  Eigen::Vector3d ypr_in_gimbal{Eigen::Vector3d::Zero()};    // yaw/pitch/roll (rad)

  /// @brief 从 YOLO 输出构造激光接收器
  /// @param class_id 类别ID (0=red, 1=blue)
  /// @param confidence 置信度
  /// @param box 边界框
  /// @param keypoints 4个关键点 (左上,右上,右下,左下)
  Receiver(int class_id, float confidence, const cv::Rect & box,
        const std::vector<cv::Point2f> & keypoints);
  Receiver() = default;
};

}  // namespace tracker

#endif  // TRACKER__RECEIVER_HPP
