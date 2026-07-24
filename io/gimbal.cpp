#include "gimbal.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstring>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace io
{

static_assert(sizeof(VisionToGimbal) == 29);
static_assert(sizeof(GimbalToVision) == 43);

namespace {
constexpr float kDeg2Rad = M_PI / 180.0f;
constexpr float kRad2Deg = 180.0f / M_PI;
}

Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);
  auto com_port = yaml["com_port"]
                    ? yaml["com_port"].as<std::string>()
                    : "/dev/ttyUSB0";

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(115200);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(50);
    timeout.inter_byte_timeout = 5;
    serial_.setTimeout(timeout);
    serial_.open();
    {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      serial_.flushInput();
      serial_.flushOutput();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open {}: {}", com_port, e.what());
    return;
  }

  connected_ = true;
  tools::logger()->info("[Gimbal] Opened {} @115200", com_port);

  rx_thread_ = std::thread(&Gimbal::rx_thread_func, this);
  tx_thread_ = std::thread(&Gimbal::tx_thread_func, this);

  quat_queue_.pop();
  tools::logger()->info("[Gimbal] First quaternion received");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  tx_queue_.push(VisionToGimbal{});
  if (rx_thread_.joinable()) rx_thread_.join();
  if (tx_thread_.joinable()) tx_thread_.join();
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

void Gimbal::send_target(float yaw, float pitch)
{
  send(true, false, yaw, 0, 0, pitch, 0, 0);
}

void Gimbal::send(bool control, bool fire,
                  float yaw, float yaw_vel, float yaw_acc,
                  float pitch, float pitch_vel, float pitch_acc)
{
  // 弧度 → 度, 发送绝对目标角度 (STM32 直接当目标值用)
  VisionToGimbal pkt;
  pkt.mode      = control ? (fire ? 2 : 1) : 0;
  pkt.yaw       = yaw        * kRad2Deg;
  pkt.yaw_vel   = yaw_vel    * kRad2Deg;
  pkt.yaw_acc   = yaw_acc    * kRad2Deg;
  pkt.pitch     = pitch      * kRad2Deg;
  pkt.pitch_vel = pitch_vel  * kRad2Deg;
  pkt.pitch_acc = pitch_acc  * kRad2Deg;

  if (!control) {
    pkt.yaw   = 0;
    pkt.pitch = 0;
  }

  tx_queue_.push(pkt);
}

void Gimbal::tx_thread_func()
{
  while (!quit_) {
    VisionToGimbal pkt;
    tx_queue_.pop(pkt);
    if (quit_) break;

    VisionToGimbal newest = pkt;
    while (!tx_queue_.empty()) {
      tx_queue_.pop(newest);
    }

    std::lock_guard<std::mutex> lock(serial_mutex_);
    try {
      {
        static int cnt = 0;
        if (++cnt <= 3) {
          char hex[128]; int p = 0;
          auto * b = reinterpret_cast<const uint8_t *>(&newest);
          for (size_t i = 0; i < sizeof(newest); ++i)
            p += snprintf(hex + p, sizeof(hex) - p, "%02X ", b[i]);
          tools::logger()->info("[Gimbal] TX({}B): {}", sizeof(newest), hex);
        }
      }
      serial_.write(reinterpret_cast<uint8_t *>(&newest), sizeof(newest));
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] TX error: {}", e.what());
    }
  }
}

bool Gimbal::read_bytes(uint8_t * buf, size_t n)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  try {
    return serial_.read(buf, n) == n;
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Read error: {}", e.what());
    return false;
  }
}

void Gimbal::rx_thread_func()
{
  tools::logger()->info("[Gimbal] RX thread started");
  constexpr int PKT_SIZE = 43;
  uint8_t buf[PKT_SIZE];
  int err_count = 0;

  while (!quit_) {
    if (err_count > 100) {
      tools::logger()->warn("[Gimbal] Too many errors, reconnecting...");
      err_count = 0;
      reconnect();
      continue;
    }

    uint8_t prev = 0, cur = 0;
    while (!quit_) {
      if (!read_bytes(&cur, 1)) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        continue;
      }
      if (prev == 0x5A && cur == 0xA5) {
        buf[0] = 0x5A; buf[1] = 0xA5;
        break;
      }
      prev = cur;
    }
    if (quit_) break;

    if (!read_bytes(buf + 2, PKT_SIZE - 2)) { err_count++; continue; }
    if (buf[PKT_SIZE - 1] != 0xFE || buf[PKT_SIZE - 2] != 0x7F) { err_count++; continue; }

    memcpy(&rx_data_, buf, PKT_SIZE);
    auto t = std::chrono::steady_clock::now();

    // STM32 发的是度，转弧度存储
    float yaw_rad      = rx_data_.yaw       * kDeg2Rad;
    float pitch_rad    = rx_data_.pitch     * kDeg2Rad;
    float yaw_vel_rad  = rx_data_.yaw_vel   * kDeg2Rad;
    float pitch_vel_rad = rx_data_.pitch_vel * kDeg2Rad;

    // 合理性检查 (弧度)
    if (std::abs(yaw_vel_rad) > 35.0f || std::abs(pitch_vel_rad) > 35.0f) {
      err_count++;
      continue;
    }

    if (err_count > 0) err_count--;

    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.yaw       = yaw_rad;
      state_.yaw_vel   = yaw_vel_rad;
      state_.pitch     = pitch_rad;
      state_.pitch_vel = pitch_vel_rad;
      state_.bullet_speed = rx_data_.bullet_speed;
      state_.bullet_count = rx_data_.bullet_count;
      state_.quat      = q;

      switch (rx_data_.mode) {
        case 0: mode_ = GimbalMode::IDLE; break;
        case 1: mode_ = GimbalMode::AUTO_AIM; break;
        case 2: mode_ = GimbalMode::SMALL_BUFF; break;
        case 3: mode_ = GimbalMode::BIG_BUFF; break;
        default: mode_ = GimbalMode::IDLE; break;
      }
    }

    quat_queue_.push({q, t});
  }

  tools::logger()->info("[Gimbal] RX thread stopped");
}

void Gimbal::reconnect()
{
  for (int i = 0; i < 15 && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting {}/{}...", i + 1, 15);
    try {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      serial_.close();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      serial_.open();
      serial::Timeout timeout = serial::Timeout::simpleTimeout(50);
      timeout.inter_byte_timeout = 5;
      serial_.setTimeout(timeout);
      serial_.flushInput();
      serial_.flushOutput();
      quat_queue_.clear();
      tools::logger()->info("[Gimbal] Reconnected");
      break;
    } catch (...) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  }
}

}  // namespace io
