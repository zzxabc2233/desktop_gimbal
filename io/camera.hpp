#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <opencv2/opencv.hpp>
#include <string>

namespace io
{

/// @brief USB 摄像头采集（OpenCV VideoCapture 封装）
///
/// 支持多个摄像头实例，自动重连，曝光/增益设置。
class Camera
{
public:
  /// @param device_id 摄像头设备号 (/dev/videoN, 默认 0)
  /// @param width 图像宽度
  /// @param height 图像高度
  /// @param fps 帧率
  Camera(int device_id = 0, int width = 1280, int height = 720, int fps = 60);

  ~Camera();

  /// @brief 打开摄像头
  bool open();

  /// @brief 摄像头是否打开
  bool is_opened() const;

  /// @brief 抓取一帧 (BGR格式)
  /// @return true 成功
  bool read(cv::Mat & img);

  /// @brief 设置曝光 (手动模式)
  void set_exposure(double exposure_ms);

  /// @brief 设置增益
  void set_gain(double gain);

  int width() const { return width_; }
  int height() const { return height_; }

private:
  int device_id_;
  int width_, height_, fps_;
  cv::VideoCapture cap_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
