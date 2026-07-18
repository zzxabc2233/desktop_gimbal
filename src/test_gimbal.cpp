/// @brief 云台测试 (send_target 弧度, 内部转度发给 STM32)
/// W/S/A/D: ±5°, R: home, Q: quit

#include <cmath>
#include <iostream>
#include <string>

#include "io/gimbal.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float deg2rad(float d) { return d * M_PI / 180.0f; }
static float rad2deg(float r) { return r * 180.0f / M_PI; }

int main()
{
  io::Gimbal gimbal("configs/gimbal.yaml");

  if (!gimbal.is_connected()) {
    std::cerr << "Gimbal not connected!" << std::endl;
    return 1;
  }

  auto st = gimbal.state();
  float target_yaw = st.yaw;
  float target_pitch = st.pitch;

  std::cerr << "Connected. Yaw=" << rad2deg(st.yaw)
            << " Pitch=" << rad2deg(st.pitch) << " deg" << std::endl;
  std::cerr << "W/S/A/D: ±5°, R: home, Q: quit" << std::endl;

  bool running = true;
  while (running) {
    std::string cmd;
    std::getline(std::cin, cmd);
    if (cmd.empty()) continue;

    switch (cmd[0]) {
      case 'w': case 'W': target_pitch -= deg2rad(5); break;
      case 's': case 'S': target_pitch += deg2rad(5); break;
      case 'a': case 'A': target_yaw   -= deg2rad(5); break;
      case 'd': case 'D': target_yaw   += deg2rad(5); break;
      case 'r': case 'R':
        st = gimbal.state();
        target_yaw = st.yaw;
        target_pitch = st.pitch;
        std::cerr << "Home (hold current)." << std::endl;
        continue;
      case 'q': case 'Q': running = false; continue;
      default: continue;
    }

    gimbal.send_target(target_yaw, target_pitch);

    st = gimbal.state();
    std::cerr << "Target " << rad2deg(target_yaw) << "° "
              << rad2deg(target_pitch) << "° | "
              << "Actual " << rad2deg(st.yaw) << "° "
              << rad2deg(st.pitch) << "° | "
              << "Mode:" << static_cast<int>(gimbal.mode()) << std::endl;
  }

  return 0;
}
