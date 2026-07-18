#include "detector.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>

#include "tools/logger.hpp"

namespace tracker
{

Detector::Detector(const std::string & yaml_config_or_model, float conf_threshold,
                   float nms_threshold, int img_size)
    : conf_threshold_(conf_threshold), nms_threshold_(nms_threshold), img_size_(img_size)
{
  // 判断第一个参数是 YAML 配置文件还是模型路径
  std::string model_path;
  try {
    auto yaml = YAML::LoadFile(yaml_config_or_model);
    model_path = yaml["model_path"] ? yaml["model_path"].as<std::string>()
                                    : "export/best.xml";
    if (yaml["conf_threshold"]) conf_threshold_ = yaml["conf_threshold"].as<float>();
    if (yaml["nms_threshold"]) nms_threshold_ = yaml["nms_threshold"].as<float>();
  } catch (const std::exception &) {
    // 不是 YAML，当作模型路径
    model_path = yaml_config_or_model;
    // 如果是 .onnx 换成 .xml
    if (model_path.find(".onnx") != std::string::npos) {
      model_path.replace(model_path.rfind(".onnx"), 5, ".xml");
    }
  }

  try {
    ov::Core core;
    auto model = core.read_model(model_path);

    // 预处理：BGR uint8 → RGB float32, NCHW
    ov::preprocess::PrePostProcessor ppp(model);
    auto & input = ppp.input();
    input.tensor()
      .set_element_type(ov::element::u8)
      .set_shape({1, static_cast<size_t>(img_size_), static_cast<size_t>(img_size_), 3})
      .set_layout("NHWC")
      .set_color_format(ov::preprocess::ColorFormat::BGR);
    input.model().set_layout("NCHW");
    input.preprocess()
      .convert_element_type(ov::element::f32)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale({255.0, 255.0, 255.0});

    model = ppp.build();

    compiled_model_ = core.compile_model(
      model, "CPU",
      ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));

    loaded_ = true;
    tools::logger()->info("[Detector] Model loaded (OpenVINO): {}", model_path);
  } catch (const std::exception & e) {
    tools::logger()->error("[Detector] Failed to load model '{}': {}", model_path, e.what());
    loaded_ = false;
  }
}

cv::Mat Detector::preprocess(const cv::Mat & img)
{
  // letterbox resize → 640x640
  float scale = std::min(static_cast<float>(img_size_) / img.cols,
                          static_cast<float>(img_size_) / img.rows);
  int new_w = static_cast<int>(img.cols * scale);
  int new_h = static_cast<int>(img.rows * scale);

  cv::Mat resized;
  cv::resize(img, resized, cv::Size(new_w, new_h));

  cv::Mat padded(img_size_, img_size_, CV_8UC3, cv::Scalar(114, 114, 114));
  int dx = (img_size_ - new_w) / 2;
  int dy = (img_size_ - new_h) / 2;
  resized.copyTo(padded(cv::Rect(dx, dy, new_w, new_h)));

  // 缓存 letterbox 参数给后处理用
  letterbox_scale_ = scale;
  letterbox_dx_ = dx;
  letterbox_dy_ = dy;

  return padded;
}

std::vector<Receiver> Detector::detect(const cv::Mat & bgr_img)
{
  if (!loaded_) {
    tools::logger()->warn("[Detector] Not loaded, returning empty");
    return {};
  }

  original_size_ = cv::Size(bgr_img.cols, bgr_img.rows);
  cv::Mat input_img = preprocess(bgr_img);

  ov::Tensor input_tensor(ov::element::u8,
                          {1, static_cast<size_t>(img_size_), static_cast<size_t>(img_size_), 3},
                          input_img.data);

  auto infer_request = compiled_model_.create_infer_request();
  infer_request.set_input_tensor(input_tensor);
  infer_request.infer();

  auto output_tensor = infer_request.get_output_tensor();
  auto shape = output_tensor.get_shape();  // (1, 7, 8400)

  return postprocess(output_tensor);
}

std::vector<Receiver> Detector::postprocess(const ov::Tensor & tensor)
{
  std::vector<Receiver> receivers;

  auto shape = tensor.get_shape();
  int num_channels = static_cast<int>(shape[1]);  // 4 + nc = 7
  int num_detections = static_cast<int>(shape[2]); // 8400
  const float * data = tensor.data<const float>();

  // 张量布局: (1, C, N), C 个通道连续, 每个通道 N 个值
  const float * ch_cx  = data + 0 * num_detections;
  const float * ch_cy  = data + 1 * num_detections;
  const float * ch_w   = data + 2 * num_detections;
  const float * ch_h   = data + 3 * num_detections;

  float pad_scale = letterbox_scale_;
  float pad_x = letterbox_dx_;
  float pad_y = letterbox_dy_;

  std::vector<cv::Rect> boxes;
  std::vector<float> confidences;
  std::vector<int> class_ids;

  for (int i = 0; i < num_detections; ++i) {
    float cx = ch_cx[i];
    float cy = ch_cy[i];
    float w = ch_w[i];
    float h = ch_h[i];

    float max_conf = 0;
    int best_class = -1;
    for (int c = 0; c < num_channels - 4; ++c) {
      float score = data[(4 + c) * num_detections + i];
      if (score > max_conf) {
        max_conf = score;
        best_class = c;
      }
    }

    if (max_conf < conf_threshold_ || best_class < 0) continue;

    float x1 = (cx - w / 2.0f - pad_x) / pad_scale;
    float y1 = (cy - h / 2.0f - pad_y) / pad_scale;
    float x2 = (cx + w / 2.0f - pad_x) / pad_scale;
    float y2 = (cy + h / 2.0f - pad_y) / pad_scale;

    x1 = std::max(0.0f, x1);
    y1 = std::max(0.0f, y1);
    x2 = std::min(static_cast<float>(original_size_.width), x2);
    y2 = std::min(static_cast<float>(original_size_.height), y2);

    cv::Rect box(static_cast<int>(x1), static_cast<int>(y1),
                 static_cast<int>(x2 - x1), static_cast<int>(y2 - y1));

    boxes.push_back(box);
    confidences.push_back(max_conf);
    class_ids.push_back(best_class);
  }

  std::vector<int> nms_indices;
  cv::dnn::NMSBoxes(boxes, confidences, conf_threshold_, nms_threshold_, nms_indices);

  for (int idx : nms_indices) {
    std::vector<cv::Point2f> keypoints;
    receivers.emplace_back(class_ids[idx], confidences[idx], boxes[idx], keypoints);
  }

  return receivers;
}

}  // namespace tracker
