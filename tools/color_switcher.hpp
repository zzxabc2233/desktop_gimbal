#ifndef TOOLS__COLOR_SWITCHER_HPP
#define TOOLS__COLOR_SWITCHER_HPP

#include <opencv2/opencv.hpp>
#include <string>

#include "tasks/tracker/receiver.hpp"

namespace tools
{

/// @brief 运行时红蓝方切换器
///
/// 在主循环中通过 OpenCV waitKey 处理键盘输入，支持运行时
/// 切换敌方颜色，无需重启。按 R 切红色，按 B 切蓝色。
///
/// 使用方式：
/// @code
///   ColorSwitcher switcher(tracker::Color::red);
///   while (true) {
///     int key = cv::waitKey(1);
///     if (switcher.handle_key(key)) {
///       tracker.set_enemy_color(switcher.enemy_color());
///     }
///     switcher.draw_indicator(img);
///   }
/// @endcode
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
      default:
        break;
    }
    return false;
  }

  tracker::Color enemy_color() const { return enemy_color_; }

  std::string enemy_color_str() const
  {
    return enemy_color_ == tracker::Color::red ? "red" : "blue";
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
    bool is_red = (enemy_color_ == tracker::Color::red);
    cv::Scalar color = is_red ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);
    std::string text = std::string("ENEMY: ") + (is_red ? "RED" : "BLUE");

    cv::rectangle(img, cv::Rect(x, y - 15, 16, 16), color, -1);
    cv::putText(img, text, cv::Point(x + 22, y), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(255, 255, 255), 2);
    cv::putText(img, "[R/B]switch", cv::Point(x + 180, y), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(150, 150, 150), 1);
  }

private:
  tracker::Color enemy_color_;
  int switch_count_ = 0;
};

}  // namespace tools

#endif  // TOOLS__COLOR_SWITCHER_HPP
