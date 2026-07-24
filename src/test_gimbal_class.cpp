/// @brief 云台测试 (io::Gimbal 类版)
/// W/S/A/D: ±10°, Q: quit

#include <cmath>
#include <iostream>
#include <string>
#include "io/gimbal.hpp"

int main()
{
  io::Gimbal gimbal("configs/gimbal.yaml");
  if (!gimbal.is_connected()) { std::cerr << "No gimbal" << std::endl; return 1; }

  auto st = gimbal.state();
  float ty = st.yaw, tp = st.pitch;
  std::cerr << "Yaw=" << st.yaw*180/M_PI << "° Pitch=" << st.pitch*180/M_PI << "°\n";

  while (true) {
    std::string c; std::getline(std::cin, c); if (c.empty()) continue;
    float dy = 0, dp = 0;
    switch (c[0]) {
      case 'w': dp = -10 * M_PI/180; break;
      case 's': dp =  10 * M_PI/180; break;
      case 'a': dy = -10 * M_PI/180; break;
      case 'd': dy =  10 * M_PI/180; break;
      case 'q': return 0;
      default: continue;
    }
    ty += dy; tp += dp;
    gimbal.send_target(ty, tp);
    st = gimbal.state();
    std::cerr << "tgt y=" << ty*180/M_PI << " p=" << tp*180/M_PI
              << " | cur y=" << st.yaw*180/M_PI << " p=" << st.pitch*180/M_PI
              << " m=" << (int)gimbal.mode() << std::endl;
  }
}
