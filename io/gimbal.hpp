#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "serial/serial.h"

namespace io
{

/// @brief 桌面小云台串口通信
///
/// 协议（与电控约定，可调整）：
///   上位机 → 云台:  "Y<yaw_deg> P<pitch_deg>\n"  例: "Y12.5 P-3.2\n"
///   云台 → 上位机:  "OK\n" 或 "ERR\n"
///
/// yaw/pitch 为绝对角度(degree)，云台自行限位与平滑。
class Gimbal
{
public:
  struct State
  {
    double yaw = 0;     // 当前 yaw (rad)
    double pitch = 0;   // 当前 pitch (rad)
    bool valid = false;
  };

  /// @param config_path YAML 配置文件
  ///   需包含: com_port (串口路径), baudrate (默认115200)
  explicit Gimbal(const std::string & config_path);

  ~Gimbal();

  /// @brief 获取当前云台角度 (rad)
  State state() const;

  /// @brief 发送目标角度控制指令
  /// @param yaw 目标 yaw 角度 (rad)
  /// @param pitch 目标 pitch 角度 (rad)
  void send_target(double yaw, double pitch);

  /// @brief 发送相对增量
  void send_delta(double dyaw, double dpitch);

  /// @brief 是否连接
  bool is_connected() const { return connected_; }

private:
  std::unique_ptr<serial::Serial> serial_;
  std::string com_port_;
  int baudrate_;
  std::atomic<bool> connected_{false};

  std::atomic<double> current_yaw_{0};
  std::atomic<double> current_pitch_{0};

  std::thread read_thread_;
  std::atomic<bool> quit_{false};

  void read_loop();
  bool write_cmd(const std::string & cmd);
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
