/// WASD 增量控制云台: 每次±10°, 目标角度持续发送, 线程安全
/// yaw 无限制(360°), pitch 限位 ±35°
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>

#include "serial/serial.h"

static constexpr float PITCH_LIMIT = 35.0f;

static float clamp(float v, float lo, float hi) {
  return std::max(lo, std::min(hi, v));
}

static std::mutex ser_mutex;

static void send_pkt(serial::Serial& ser, uint8_t mode, float yaw_deg, float pitch_deg)
{
  uint8_t pkt[29] = {0};
  pkt[0] = 0x5A; pkt[1] = 0xA5; pkt[2] = mode;
  memcpy(pkt + 3,  &yaw_deg,   4);
  memcpy(pkt + 15, &pitch_deg, 4);
  pkt[27] = 0x7F; pkt[28] = 0xFE;

  std::lock_guard<std::mutex> lock(ser_mutex);
  ser.write(pkt, 29);
}

int main()
{
  serial::Serial ser;
  ser.setPort("/dev/ttyUSB0");
  ser.setBaudrate(115200);
  serial::Timeout to = serial::Timeout::simpleTimeout(50);
  to.inter_byte_timeout = 5;
  ser.setTimeout(to);
  ser.open();

  std::atomic<bool> run{true};
  std::atomic<float> cur_y{0}, cur_p{0};
  std::atomic<int> cur_mode{0};

  // RX 线程
  std::thread rx([&]() {
    uint8_t buf[43];
    uint8_t prev = 0, cur = 0;
    try {
      while (run) {
        uint8_t b;
        {
          std::lock_guard<std::mutex> lock(ser_mutex);
          if (ser.read(&b, 1) != 1) continue;
        }
        cur = b;
        if (prev == 0x5A && cur == 0xA5) {
          buf[0] = 0x5A; buf[1] = 0xA5;
          {
            std::lock_guard<std::mutex> lock(ser_mutex);
            if (ser.read(buf + 2, 41) != 41) continue;
          }
          if (buf[42] == 0xFE && buf[41] == 0x7F) {
            float y, p;
            memcpy(&y, buf + 19, 4);
            memcpy(&p, buf + 27, 4);
            cur_y.store(y);
            cur_p.store(p);
            cur_mode.store(buf[2]);
          }
        }
        prev = cur;
      }
    } catch (const std::exception& e) {
      std::cerr << "\n[RX线程异常] " << e.what() << std::endl;
      run = false;
    }
  });

  // 初始读取当前角度作为目标起点
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  float start_y = cur_y.load(), start_p = cur_p.load();
  std::cerr << "起始: yaw=" << start_y << "° pitch=" << start_p << "° mode=" << cur_mode.load()
            << "\nW=上+10°  S=下-10°  A=左-10°  D=右+10°  Q=退出\n" << std::endl;

  float tgt_y = start_y, tgt_p = start_p;

  // TX 线程: 持续发送当前目标角度, 保持 STM32 在线
  std::thread tx([&]() {
    while (run) {
      send_pkt(ser, 1, tgt_y, tgt_p);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  // 主线程: 处理键盘输入
  while (run) {
    std::cerr << "\rRX y=" << cur_y.load() << " p=" << cur_p.load()
              << " | tgt y=" << tgt_y << " p=" << tgt_p << " > " << std::flush;

    std::string c; std::getline(std::cin, c);
    if (c.empty()) continue;

    switch (c[0]) {
      case 'w': tgt_p += 10; break;
      case 's': tgt_p -= 10; break;
      case 'a': tgt_y -= 10; break;
      case 'd': tgt_y += 10; break;
      case 'q': run = false; break;
    }
    tgt_p = clamp(tgt_p, -PITCH_LIMIT, PITCH_LIMIT);
    if (tgt_p <= -PITCH_LIMIT || tgt_p >= PITCH_LIMIT) std::cerr << " [PITCH限位!]";
  }

  // 停止
  run = false;
  send_pkt(ser, 0, 0, 0);  // 回 mode=0
  rx.join();
  tx.join();
  ser.close();
  return 0;
}
