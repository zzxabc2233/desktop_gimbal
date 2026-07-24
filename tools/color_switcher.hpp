#ifndef TOOLS__COLOR_SWITCHER_HPP
#define TOOLS__COLOR_SWITCHER_HPP

#include <opencv2/opencv.hpp>
#include <string>

#include "tasks/tracker/receiver.hpp"

namespace tools
{

/// @brief 运行时红蓝紫切换器
///
/// 在主循环中通过 OpenCV waitKey 处理键盘输入，支持运行时
/// 切换敌方颜色，无需重启。按 R 切红色，按 B 切蓝色，按 P 切紫色。
class ColorSwitcher
{
public:
  explicit ColorSwitcher(tracker::Color initial = tracker::Color::red) : enemy_color_(initial) {}

  /// @return true 若颜色发生了切换
  bool handle_key(int key)
  {
    if (key == -1) return false;

    switch (key) {
      case 'r':
      case 'R':
        if (enemy_color_ != tracker::Color::red) {
          enemy_color_ = tracker::Color::red;
          switch_count_++;
          return true;
        }
        break;
      case 'b':
      case 'B':
        if (enemy_color_ != tracker::Color::blue) {
          enemy_color_ = tracker::Color::blue;
          switch_count_++;
          return true;
        }
        break;
      case 'p':
      case 'P':
        if (enemy_color_ != tracker::Color::purple) {
          enemy_color_ = tracker::Color::purple;
          switch_count_++;
          return true;
        }
        break;
      default:
        break;
    }
    return false;
  }

  tracker::Color enemy_color() const { return enemy_color_; }

  std::string enemy_color_str() const
  {
    switch (enemy_color_) {
      case tracker::Color::red:    return "red";
      case tracker::Color::blue:   return "blue";
      case tracker::Color::purple: return "purple";
      default:                     return "?";
    }
  }

  void set_enemy_color(tracker::Color c)
  {
    if (enemy_color_ != c) {
      enemy_color_ = c;
      switch_count_++;
    }
  }

  void toggle()
  {
    enemy_color_ =
      (enemy_color_ == tracker::Color::red) ? tracker::Color::blue : tracker::Color::red;
    switch_count_++;
  }

  int switch_count() const { return switch_count_; }

  void draw_indicator(cv::Mat & img, int x = 10, int y = 30) const
  {
    cv::Scalar color;
    std::string text;
    switch (enemy_color_) {
      case tracker::Color::red:
        color = cv::Scalar(0, 0, 255);
        text = "ENEMY: RED";
        break;
      case tracker::Color::blue:
        color = cv::Scalar(255, 0, 0);
        text = "ENEMY: BLUE";
        break;
      case tracker::Color::purple:
        color = cv::Scalar(255, 0, 255);
        text = "ENEMY: PURPLE";
        break;
      default:
        color = cv::Scalar(128, 128, 128);
        text = "ENEMY: ?";
        break;
    }

    cv::rectangle(img, cv::Rect(x, y - 15, 16, 16), color, -1);
    cv::putText(img, text, cv::Point(x + 22, y), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(255, 255, 255), 2);
    cv::putText(img, "[R/B/P]switch", cv::Point(x + 200, y), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(150, 150, 150), 1);
  }

private:
  tracker::Color enemy_color_;
  int switch_count_ = 0;
};

}  // namespace tools

#endif  // TOOLS__COLOR_SWITCHER_HPP
