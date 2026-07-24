#ifndef TRACKER__DETECTOR_HPP
#define TRACKER__DETECTOR_HPP

#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>
#include <vector>

#include "receiver.hpp"

namespace tracker
{

/// @brief YOLO 检测器（OpenVINO 推理）
///
/// 使用 YOLO11 导出的 OpenVINO IR 模型 (.xml/.bin) 进行检测。
/// 支持自动从 YAML 配置文件或直接模型路径加载。
class Detector
{
public:
  /// @param model_or_config 模型路径 ("export/best.xml" 或 "export/best.onnx")
  ///                       或 YAML 配置文件路径 (含 model_path 字段)
  /// @param conf_threshold 置信度阈值
  /// @param nms_threshold NMS IoU 阈值
  /// @param img_size 模型输入尺寸 (默认 640)
  Detector(const std::string & model_or_config, float conf_threshold = 0.5f,
           float nms_threshold = 0.4f, int img_size = 640);

  /// @brief 检测一帧图像中的目标
  std::vector<Receiver> detect(const cv::Mat & bgr_img);

  /// @brief 是否成功加载模型
  bool is_loaded() const { return loaded_; }

  /// @brief 启用/禁用 CV fallback（YOLO 无检测时用传统视觉查找暗色矩形）
  void set_cv_fallback(bool enable) { use_cv_fallback_ = enable; }

  /// @brief 是否启用了 CV fallback
  bool cv_fallback_enabled() const { return use_cv_fallback_; }

private:
  ov::CompiledModel compiled_model_;
  float conf_threshold_;
  float nms_threshold_;
  int img_size_;
  bool loaded_ = false;

  cv::Size original_size_;
  float letterbox_scale_ = 1.0f;
  int letterbox_dx_ = 0;
  int letterbox_dy_ = 0;

  cv::Mat preprocess(const cv::Mat & img);
  std::vector<Receiver> postprocess(const ov::Tensor & tensor);

  /// @brief CV fallback: 用传统视觉检测暗色矩形板（灭灯状态）
  std::vector<Receiver> cv_fallback_detect(const cv::Mat & bgr_img);

  bool use_cv_fallback_ = false;
};

}  // namespace tracker

#endif  // TRACKER__DETECTOR_HPP
