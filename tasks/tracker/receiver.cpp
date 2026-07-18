#include "receiver.hpp"

namespace tracker
{

Receiver::Receiver(int class_id, float confidence, const cv::Rect & box,
             const std::vector<cv::Point2f> & keypoints)
    : class_id(class_id), confidence(confidence), box(box)
{
  // 颜色: class 0 = red, class 1 = blue
  color = (class_id == 0) ? Color::red : Color::blue;

  // 关键点排序 (左上→右上→右下→左下)
  if (keypoints.size() == 4) {
    points = keypoints;
  } else {
    // 降级: 用 bbox 四角代替
    points = {
      cv::Point2f(box.x, box.y),
      cv::Point2f(box.x + box.width, box.y),
      cv::Point2f(box.x + box.width, box.y + box.height),
      cv::Point2f(box.x, box.y + box.height)
    };
  }

  // 图像中心 = 4个关键点均值
  center = cv::Point2f(0, 0);
  for (const auto & p : points) center += p;
  center *= 0.25f;
}

}  // namespace tracker
