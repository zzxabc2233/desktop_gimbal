#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>

#include "tools/logger.hpp"

namespace tracker
{

Tracker::Tracker(const std::string & config_path, Solver & solver)
    : solver_(solver)
{
  auto yaml = YAML::LoadFile(config_path);

  if (yaml["tracker"]) {
    auto t = yaml["tracker"];
    min_detect_confirm_ = t["min_detect_confirm"].as<int>(3);
    max_lost_frames_ = t["max_lost_frames"].as<int>(30);
    max_lost_timeout_ = t["max_lost_timeout"].as<int>(90);
  }

  tools::logger()->info("[Tracker] Initialized. State: SEARCHING");
}

std::string Tracker::state_str() const
{
  switch (state_) {
    case State::SEARCHING: return "SEARCHING";
    case State::TRACKING:  return "TRACKING";
    case State::LOST:      return "LOST";
    default:               return "UNKNOWN";
  }
}

const Target * Tracker::track(const std::vector<Receiver> & receivers,
                               std::chrono::steady_clock::time_point t)
{
  last_t_ = t;

  Receiver * matched = nullptr;

  if (target_active_ && state_ == State::TRACKING) {
    // 优先匹配当前目标
    matched = match_target(receivers);
  }

  if (!matched) {
    // 找最佳新目标
    matched = find_best(receivers);
  }

  bool detected = (matched != nullptr);
  update_state_machine(detected);

  switch (state_) {
    case State::TRACKING:
      if (matched) {
        // PnP 解算
        solver_.solve(*matched);
        // 更新 EKF
        if (target_active_) {
          target_.predict(t);
          target_.update(*matched);
        } else {
          // 首次锁定
          target_ = Target(*matched, t, 0.033);  // 假设~30fps
          target_active_ = true;
        }
        last_xyz_ = matched->xyz_in_gimbal;

        // 计算 yaw/pitch
        target_yaw_ = std::atan2(last_xyz_.y(), last_xyz_.x());
        target_pitch_ = -std::atan2(last_xyz_.z(),
                                     std::sqrt(last_xyz_.x() * last_xyz_.x()
                                             + last_xyz_.y() * last_xyz_.y()));
      } else {
        // 跟踪中丢帧：EKF 预测
        if (target_active_) {
          target_.predict_only(t);
          auto x = target_.ekf_x();
          last_xyz_ = Eigen::Vector3d(x(0), x(2), x(4));
          target_yaw_ = std::atan2(last_xyz_.y(), last_xyz_.x());
          target_pitch_ = -std::atan2(last_xyz_.z(),
                                       std::sqrt(last_xyz_.x() * last_xyz_.x()
                                               + last_xyz_.y() * last_xyz_.y()));
        }
      }
      break;

    case State::LOST:
      // 丢失目标：保持最后位置 + 小幅扫描
      if (target_active_) {
        target_.predict_only(t);
        auto x = target_.ekf_x();
        last_xyz_ = Eigen::Vector3d(x(0), x(2), x(4));
      }
      target_yaw_ += search_direction_ * search_speed_ * 0.033;  // 约33ms一帧
      if (std::abs(target_yaw_) > search_range_) {
        search_direction_ *= -1.0;  // 反向扫描
      }
      break;

    case State::SEARCHING:
    default:
      // 无目标，保持当前位置
      target_active_ = false;
      break;
  }

  return target_active_ ? &target_ : nullptr;
}

Eigen::Vector2d Tracker::gimbal_command() const
{
  return {target_yaw_, target_pitch_};
}

Receiver * Tracker::match_target(const std::vector<Receiver> & receivers)
{
  if (!target_active_ || receivers.empty()) return nullptr;

  // 用 EKF 预测位置反投影到图像，找最近的检测
  auto x = target_.ekf_x();
  Eigen::Vector3d pred_xyz(x(0), x(2), x(4));

  // 简化：找同类颜色中置信度最高的
  Receiver * best = nullptr;
  double best_conf = 0;
  for (auto & receiver : const_cast<std::vector<Receiver> &>(receivers)) {
    if (receiver.color == enemy_color_ && receiver.confidence > best_conf) {
      best_conf = receiver.confidence;
      best = &receiver;
    }
  }
  return best;
}

Receiver * Tracker::find_best(const std::vector<Receiver> & receivers)
{
  if (receivers.empty()) return nullptr;

  Receiver * best = nullptr;
  double best_conf = 0;
  for (auto & receiver : const_cast<std::vector<Receiver> &>(receivers)) {
    if (receiver.color == enemy_color_ && receiver.confidence > best_conf) {
      best_conf = receiver.confidence;
      best = &receiver;
    }
  }
  return best;
}

void Tracker::update_state_machine(bool detected)
{
  switch (state_) {
    case State::SEARCHING:
      if (detected) {
        detect_count_++;
        if (detect_count_ >= min_detect_confirm_) {
          state_ = State::TRACKING;
          lost_count_ = 0;
          tools::logger()->info("[Tracker] SEARCHING → TRACKING");
        }
      } else {
        detect_count_ = 0;
      }
      break;

    case State::TRACKING:
      if (detected) {
        lost_count_ = 0;
      } else {
        lost_count_++;
        if (lost_count_ >= max_lost_frames_) {
          state_ = State::LOST;
          lost_count_ = 0;
          search_yaw_offset_ = 0;
          search_direction_ = 1.0;
          tools::logger()->warn("[Tracker] TRACKING → LOST ({} frames)", max_lost_frames_);
        }
      }
      break;

    case State::LOST:
      if (detected) {
        state_ = State::TRACKING;
        lost_count_ = 0;
        tools::logger()->info("[Tracker] LOST → TRACKING (re-acquired)");
      } else {
        lost_count_++;
        if (lost_count_ >= max_lost_timeout_) {
          state_ = State::SEARCHING;
          detect_count_ = 0;
          target_active_ = false;
          tools::logger()->warn("[Tracker] LOST → SEARCHING (timeout)");
        }
      }
      break;
  }
}

}  // namespace tracker
