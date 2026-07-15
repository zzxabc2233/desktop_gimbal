#include "detector.hpp"

#include <cmath>

#include "tools/logger.hpp"

namespace tracker
{

Detector::Detector(const std::string & model_path, float conf_threshold,
                   float nms_threshold, int img_size)
    : conf_threshold_(conf_threshold), nms_threshold_(nms_threshold), img_size_(img_size)
{
  try {
    net_ = cv::dnn::readNetFromONNX(model_path);
    // 尝试 CUDA 后端，不行就用 CPU
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_CUDA);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CUDA);
    loaded_ = true;
    tools::logger()->info("[Detector] Model loaded: {}", model_path);
  } catch (const cv::Exception & e) {
    try {
      // 降级到 CPU
      net_ = cv::dnn::readNetFromONNX(model_path);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      loaded_ = true;
      tools::logger()->info("[Detector] Model loaded (CPU fallback): {}", model_path);
    } catch (const cv::Exception & e2) {
      tools::logger()->error("[Detector] Failed to load model: {}", e2.what());
      loaded_ = false;
    }
  }
}

cv::Mat Detector::preprocess(const cv::Mat & img)
{
  // letterbox resize
  cv::Mat resized;
  float scale = std::min(static_cast<float>(img_size_) / img.cols,
                         static_cast<float>(img_size_) / img.rows);
  cv::Size new_size(static_cast<int>(img.cols * scale),
                    static_cast<int>(img.rows * scale));
  cv::resize(img, resized, new_size);

  // pad to square
  cv::Mat padded(img_size_, img_size_, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(padded(cv::Rect((img_size_ - new_size.width) / 2,
                                  (img_size_ - new_size.height) / 2,
                                  new_size.width, new_size.height)));

  // blob: normalize to [0,1], swap channels to RGB, NCHW
  cv::Mat blob = cv::dnn::blobFromImage(padded, 1.0 / 255.0, cv::Size(img_size_, img_size_),
                                        cv::Scalar(), true, false);
  return blob;
}

std::vector<Armor> Detector::detect(const cv::Mat & bgr_img)
{
  if (!loaded_) {
    tools::logger()->warn("[Detector] Not loaded, returning empty");
    return {};
  }

  cv::Size original_size(bgr_img.cols, bgr_img.rows);
  cv::Mat blob = preprocess(bgr_img);

  net_.setInput(blob);
  std::vector<cv::Mat> outputs;
  net_.forward(outputs, net_.getUnconnectedOutLayersNames());

  if (outputs.empty()) {
    tools::logger()->warn("[Detector] No output from model");
    return {};
  }

  return postprocess(outputs[0], original_size);
}

std::vector<Armor> Detector::postprocess(const cv::Mat & output, const cv::Size & original_size)
{
  std::vector<Armor> armors;

  // output shape: (1, N, 8400) 或 (1, 10, 8400)
  // N = 6 (no keypoints) 或 10 (4 keypoints)
  int num_channels = output.size[1];
  int num_detections = output.size[2];

  float scale_x = static_cast<float>(original_size.width) / img_size_;
  float scale_y = static_cast<float>(original_size.height) / img_size_;

  // 建立 padding 偏移修正
  float pad_scale = std::min(static_cast<float>(img_size_) / original_size.width,
                             static_cast<float>(img_size_) / original_size.height);
  float pad_x = (img_size_ - original_size.width * pad_scale) / 2.0f;
  float pad_y = (img_size_ - original_size.height * pad_scale) / 2.0f;

  bool has_keypoints = (num_channels >= 10);

  for (int i = 0; i < num_detections; ++i) {
    float * data = reinterpret_cast<float *>(output.data) + i * num_channels;

    float cx = data[0];
    float cy = data[1];
    float w = data[2];
    float h = data[3];
    float obj_conf = data[4];

    // 找最高类别分数
    float max_cls_conf = 0;
    int best_class = -1;
    for (int c = 0; c < 2; ++c) {  // 仅2类: red, blue
      float conf = data[5 + c];
      if (conf > max_cls_conf) {
        max_cls_conf = conf;
        best_class = c;
      }
    }

    float confidence = obj_conf * max_cls_conf;
    if (confidence < conf_threshold_ || best_class < 0) continue;

    // 边界框（模型坐标 → 原始图像坐标）
    float x1 = (cx - w / 2 - pad_x) / pad_scale;
    float y1 = (cy - h / 2 - pad_y) / pad_scale;
    float x2 = (cx + w / 2 - pad_x) / pad_scale;
    float y2 = (cy + h / 2 - pad_y) / pad_scale;

    cv::Rect box(static_cast<int>(x1), static_cast<int>(y1),
                 static_cast<int>(x2 - x1), static_cast<int>(y2 - y1));

    // 关键点
    std::vector<cv::Point2f> keypoints;
    if (has_keypoints) {
      for (int k = 0; k < 4; ++k) {
        float kx = (data[6 + k * 2] - pad_x) / pad_scale;
        float ky = (data[6 + k * 2 + 1] - pad_y) / pad_scale;
        keypoints.emplace_back(kx, ky);
      }
    }

    armors.emplace_back(best_class, confidence, box, keypoints);
  }

  return armors;
}

}  // namespace tracker
