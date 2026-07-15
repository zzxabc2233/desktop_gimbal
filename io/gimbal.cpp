#include "gimbal.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <sstream>

#include "tools/logger.hpp"

namespace io
{

Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);

  com_port_ = yaml["gimbal_com_port"]
                ? yaml["gimbal_com_port"].as<std::string>()
                : "/dev/ttyUSB0";
  baudrate_ = yaml["gimbal_baudrate"] ? yaml["gimbal_baudrate"].as<int>() : 115200;

  try {
    serial_ = std::make_unique<serial::Serial>();
    serial_->setPort(com_port_);
    serial_->setBaudrate(baudrate_);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(50);
    serial_->setTimeout(timeout);
    serial_->open();
    connected_ = true;
    tools::logger()->info("[Gimbal] Connected to {} @ {} baud", com_port_, baudrate_);
  } catch (const std::exception & e) {
    connected_ = false;
    tools::logger()->error("[Gimbal] Failed to open {}: {}", com_port_, e.what());
  }

  if (connected_) {
    read_thread_ = std::thread(&Gimbal::read_loop, this);
  }
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (read_thread_.joinable()) read_thread_.join();
  if (serial_ && serial_->isOpen()) serial_->close();
}

Gimbal::State Gimbal::state() const
{
  return {current_yaw_.load(), current_pitch_.load(), connected_.load()};
}

void Gimbal::send_target(double yaw, double pitch)
{
  double yaw_deg = yaw * 180.0 / M_PI;
  double pitch_deg = pitch * 180.0 / M_PI;

  // 协议: "Y<yaw> P<pitch>\n"
  std::ostringstream oss;
  oss.precision(2);
  oss << std::fixed << "Y" << yaw_deg << " P" << pitch_deg << "\n";
  write_cmd(oss.str());
}

void Gimbal::send_delta(double dyaw, double dpitch)
{
  double yaw_deg = dyaw * 180.0 / M_PI;
  double pitch_deg = dpitch * 180.0 / M_PI;

  std::ostringstream oss;
  oss.precision(2);
  oss << std::fixed << "DY" << yaw_deg << " DP" << pitch_deg << "\n";
  write_cmd(oss.str());
}

void Gimbal::read_loop()
{
  while (!quit_) {
    try {
      if (serial_->available()) {
        std::string line = serial_->readline(256, "\n");
        // 简易解析: 云台可能回传角度信息
        // 格式: "A<yaw> <pitch>\n"
        if (line.size() > 1 && line[0] == 'A') {
          double yaw, pitch;
          if (sscanf(line.c_str(), "A%lf %lf", &yaw, &pitch) == 2) {
            current_yaw_ = yaw * M_PI / 180.0;
            current_pitch_ = pitch * M_PI / 180.0;
          }
        }
      }
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Read error: {}", e.what());
      connected_ = false;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

bool Gimbal::write_cmd(const std::string & cmd)
{
  if (!connected_) return false;
  try {
    serial_->write(cmd);
    return true;
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Write error: {}", e.what());
    connected_ = false;
    return false;
  }
}

}  // namespace io
