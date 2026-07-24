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

  auto receivers = postprocess(output_tensor);

  // ---- CV Fallback: YOLO 没检测到时用传统视觉查找暗色矩形 ----
  if (receivers.empty() && use_cv_fallback_) {
    receivers = cv_fallback_detect(bgr_img);
  }

  return receivers;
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

std::vector<Receiver> Detector::cv_fallback_detect(const cv::Mat & bgr_img)
{
  int img_area = bgr_img.cols * bgr_img.rows;

  // ---- 辅助 lambda：对一张二值 mask 找轮廓，用凸性缺陷过滤，返回最佳匹配 ----
  auto score_mask = [&](const cv::Mat & binary) -> std::tuple<double, std::vector<cv::Point>, cv::RotatedRect> {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_score = 0;
    std::vector<cv::Point> best_hull;
    cv::RotatedRect best_rrect;

    for (size_t i = 0; i < contours.size(); ++i) {
      double area = cv::contourArea(contours[i]);
      if (area < img_area * 0.003 || area > img_area * 0.8) continue;

      std::vector<int> hull_idx;
      cv::convexHull(contours[i], hull_idx, false);
      if (hull_idx.size() < 3) continue;

      std::vector<cv::Point> hull;
      cv::convexHull(contours[i], hull);
      if (cv::contourArea(hull) < 1.0) continue;

      std::vector<cv::Vec4i> defects;
      try { cv::convexityDefects(contours[i], hull_idx, defects); }
      catch (...) { continue; }

      int sig = 0;
      for (const auto & d : defects) {
        if (d[3] / 256.0f >= 2.0f) sig++;
      }
      if (sig < 1 || sig > 6) continue;

      cv::RotatedRect rr = cv::minAreaRect(hull);
      float rw = rr.size.width, rh = rr.size.height;
      if (rw < 5 || rh < 5) continue;
      float aspect = std::max(rw, rh) / std::min(rw, rh);
      if (aspect < 1.05f || aspect > 2.5f) continue;

      double score = area * (1.0 + sig * 0.3);
      if (score > best_score) {
        best_score = score;
        best_hull = hull;
        best_rrect = rr;
      }
    }
    return {best_score, best_hull, best_rrect};
  };

  // ---- 策略1: 暗色区域（CLAHE + Otsu 反阈值） ----
  cv::Mat gray, dark_mask;
  cv::cvtColor(bgr_img, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, gray, cv::Size(7, 7), 0);
  cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
  clahe->apply(gray, gray);
  cv::threshold(gray, dark_mask, 0, 255, cv::THRESH_BINARY_INV | cv::THRESH_OTSU);
  cv::Mat k7 = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
  cv::morphologyEx(dark_mask, dark_mask, cv::MORPH_CLOSE, k7, cv::Point(-1, -1), 2);

  auto [dark_score, dark_hull, dark_rrect] = score_mask(dark_mask);

  // ---- 策略2: 彩色区域（HSV 饱和度 + 明度过滤，抓任意颜色目标） ----
  cv::Mat hsv, color_mask;
  cv::cvtColor(bgr_img, hsv, cv::COLOR_BGR2HSV);
  cv::inRange(hsv, cv::Scalar(0, 40, 30), cv::Scalar(180, 255, 255), color_mask);
  cv::morphologyEx(color_mask, color_mask, cv::MORPH_CLOSE, k7, cv::Point(-1, -1), 2);

  auto [color_score, color_hull, color_rrect] = score_mask(color_mask);

  // ---- 选得分最高的 ----
  double best_score;
  std::vector<cv::Point> best_hull;
  cv::RotatedRect best_rrect;

  if (dark_score >= color_score && dark_score > 0) {
    best_score = dark_score;
    best_hull = dark_hull;
    best_rrect = dark_rrect;
  } else if (color_score > 0) {
    best_score = color_score;
    best_hull = color_hull;
    best_rrect = color_rrect;
  } else {
    return {};
  }

  // ---- 构造 Receiver ----
  cv::Point2f rrect_pts[4];
  best_rrect.points(rrect_pts);

  std::vector<cv::Point2f> corners(rrect_pts, rrect_pts + 4);
  std::sort(corners.begin(), corners.end(),
            [](const cv::Point2f & a, const cv::Point2f & b) { return a.y < b.y; });

  cv::Point2f tl, tr, br, bl;
  if (corners[0].x < corners[1].x) { tl = corners[0]; tr = corners[1]; }
  else                             { tl = corners[1]; tr = corners[0]; }
  if (corners[2].x < corners[3].x) { bl = corners[2]; br = corners[3]; }
  else                             { bl = corners[3]; br = corners[2]; }

  cv::Rect box = best_rrect.boundingRect();
  std::vector<cv::Point2f> keypoints = {tl, tr, br, bl};

  std::vector<Receiver> receivers;
  receivers.emplace_back(3 /*class_id=black*/, 0.0f, box, keypoints);
  return receivers;
}

}  // namespace tracker
