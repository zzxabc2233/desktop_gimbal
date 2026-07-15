#ifndef TRACKER__DETECTOR_HPP
#define TRACKER__DETECTOR_HPP

#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "armor.hpp"

namespace tracker
{

/// @brief YOLO 检测器（OpenCV DNN + ONNX）
///
/// 使用 YOLOv8/YOLO11 导出的 ONNX 模型进行装甲板关键点检测。
/// 模型需输出 (1, 6, 8400) 或 (1, 10, 8400) 格式：
///   - 无关键点: [cx, cy, w, h, conf, class_0, class_1]
///   - 有关键点: [cx, cy, w, h, conf, class_0, class_1, k0x, k0y, k1x, k1y, k2x, k3y, k4x, k4y]
class Detector
{
public:
  /// @param model_path ONNX 模型路径
  /// @param conf_threshold 置信度阈值
  /// @param nms_threshold NMS IoU 阈值
  /// @param img_size 模型输入尺寸 (默认 640)
  Detector(const std::string & model_path, float conf_threshold = 0.5f,
           float nms_threshold = 0.4f, int img_size = 640);

  /// @brief 检测一帧图像中的装甲板
  std::vector<Armor> detect(const cv::Mat & bgr_img);

  /// @brief 是否成功加载模型
  bool is_loaded() const { return loaded_; }

private:
  cv::dnn::Net net_;
  float conf_threshold_;
  float nms_threshold_;
  int img_size_;
  bool loaded_ = false;

  /// @brief 预处理: resize + normalize + blob
  cv::Mat preprocess(const cv::Mat & img);

  /// @brief 后处理: 解析输出 → Armor 列表
  std::vector<Armor> postprocess(const cv::Mat & output, const cv::Size & original_size);
};

}  // namespace tracker

#endif  // TRACKER__DETECTOR_HPP
