#include "camera.hpp"

#include "tools/logger.hpp"

namespace io
{

Camera::Camera(int device_id, int width, int height, int fps)
    : device_id_(device_id), width_(width), height_(height), fps_(fps)
{
}

Camera::~Camera()
{
  if (cap_.isOpened()) cap_.release();
}

bool Camera::open()
{
  cap_.open(device_id_, cv::CAP_V4L2);
  if (!cap_.isOpened()) {
    tools::logger()->error("[Camera] Failed to open /dev/video{}", device_id_);
    return false;
  }

  // V4L2 后端: 设置 MJPG 格式以支持高帧率
  cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
  cap_.set(cv::CAP_PROP_FPS, fps_);
  cap_.set(cv::CAP_PROP_BUFFERSIZE, 2);  // 小缓冲减少延迟

  tools::logger()->info("[Camera] Opened /dev/video{} ({}, {})", device_id_, width_, height_);
  return true;
}

bool Camera::is_opened() const
{
  return cap_.isOpened();
}

bool Camera::read(cv::Mat & img)
{
  if (!cap_.isOpened()) return false;
  return cap_.read(img);
}

void Camera::set_exposure(double exposure_ms)
{
  if (!cap_.isOpened()) return;
  cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, 1);  // 手动曝光
  cap_.set(cv::CAP_PROP_EXPOSURE, exposure_ms);
}

void Camera::set_gain(double gain)
{
  if (!cap_.isOpened()) return;
  cap_.set(cv::CAP_PROP_GAIN, gain);
}

}  // namespace io
