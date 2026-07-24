#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{

struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {0x5A, 0xA5};
  uint8_t mode;
  float q[4];
  float yaw, yaw_vel;
  float pitch, pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
  uint8_t tail[2] = {0x7F, 0xFE};
};

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {0x5A, 0xA5};
  uint8_t mode;
  float yaw, yaw_vel, yaw_acc;
  float pitch, pitch_vel, pitch_acc;
  uint8_t tail[2] = {0x7F, 0xFE};
};

enum class GimbalMode { IDLE, AUTO_AIM, SMALL_BUFF, BIG_BUFF };

struct GimbalState
{
  float yaw = 0, yaw_vel = 0;
  float pitch = 0, pitch_vel = 0;
  float bullet_speed = 0;
  uint16_t bullet_count = 0;
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
};

class Gimbal
{
public:
  explicit Gimbal(const std::string & config_path);
  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  bool is_connected() const { return connected_; }

  /// @param yaw/pitch 绝对目标角度 (rad), 内部自动计算增量
  void send(bool control, bool fire,
            float yaw, float yaw_vel, float yaw_acc,
            float pitch, float pitch_vel, float pitch_acc);

  void send_target(float yaw, float pitch);

private:
  serial::Serial serial_;
  std::atomic<bool> connected_{false};
  std::atomic<bool> quit_{false};

  std::thread rx_thread_;
  std::thread tx_thread_;

  mutable std::mutex state_mutex_;
  mutable std::mutex serial_mutex_;

  GimbalToVision rx_data_;
  tools::ThreadSafeQueue<VisionToGimbal, true> tx_queue_{128};

  GimbalMode mode_{GimbalMode::IDLE};
  GimbalState state_;

  tools::ThreadSafeQueue<
    std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>, true>
    quat_queue_{1000};

  bool read_bytes(uint8_t * buf, size_t n);
  void rx_thread_func();
  void tx_thread_func();
  void reconnect();
};

}  // namespace io

#endif
