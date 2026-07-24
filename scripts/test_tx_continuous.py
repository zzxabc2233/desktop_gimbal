#!/usr/bin/env python3
"""连续发信测试：持续发送目标角度，观测云台转动"""
import serial, struct, time

PORT, BAUD = "/dev/ttyUSB0", 115200
TARGET_YAW = 10.0    # 目标偏航角（度）
TARGET_PITCH = -5.0  # 目标俯仰角（度）
DURATION = 5.0       # 持续发送秒数
INTERVAL = 0.02      # 发送间隔（50Hz）

def build_packet(mode, yaw_deg, pitch_deg):
    pkt = bytearray(29)
    pkt[0], pkt[1], pkt[2] = 0x5A, 0xA5, mode
    struct.pack_into('<f', pkt, 3,  yaw_deg)
    struct.pack_into('<f', pkt, 15, pitch_deg)
    pkt[27], pkt[28] = 0x7F, 0xFE
    return bytes(pkt)

def read_one_frame(ser):
    """读一帧 43 字节，返回 (mode, yaw, pitch) 或 None"""
    buf, prev = bytearray(), 0
    deadline = time.time() + 0.2
    while time.time() < deadline:
        b = ser.read(1)
        if not b: continue
        cur = b[0]
        if len(buf) == 0:
            if cur == 0x5A: buf.append(cur)
        elif len(buf) == 1:
            if cur == 0xA5: buf.append(cur)
            else: buf.clear()
        else:
            buf.append(cur)
            if len(buf) >= 43:
                if buf[41] == 0x7F and buf[42] == 0xFE:
                    mode = buf[2]
                    yaw, pitch = struct.unpack_from('<ff', buf, 19)[0], struct.unpack_from('<ff', buf, 27)[0]
                    return mode, yaw, pitch
                buf.clear()
    return None

ser = serial.Serial(PORT, BAUD, timeout=0.05)
ser.reset_input_buffer()
pkt = build_packet(1, TARGET_YAW, TARGET_PITCH)

print(f"目标: yaw={TARGET_YAW}°  pitch={TARGET_PITCH}°  mode=1(AUTO_AIM)")
print(f"策略: 以 50Hz 连续发送 {DURATION}s")
print()

# 发送前读取当前状态
init = read_one_frame(ser)
if init:
    print(f"初始状态: yaw={init[1]:.2f}°  pitch={init[2]:.2f}°  mode={init[0]}")
else:
    print("初始状态: 未读到")

print(f"\n开始连续发送... (共 {DURATION}s)")
print(f"{'时间':>6s}  {'TX yaw':>8s}  {'TX pitch':>8s}  {'RX yaw':>8s}  {'RX pitch':>8s}  {'mode':>4s}")
print("-" * 55)

start = time.time()
last_print = 0
tx_count = 0

while time.time() - start < DURATION:
    ser.write(pkt)
    tx_count += 1

    now = time.time()
    if now - last_print >= 0.2:  # 每 0.2s 打印一次
        elapsed = now - start
        rx = read_one_frame(ser)
        if rx:
            print(f"{elapsed:5.1f}s  {TARGET_YAW:8.1f}  {TARGET_PITCH:8.1f}  {rx[1]:8.2f}  {rx[2]:8.2f}  {rx[0]:4d}")
        else:
            print(f"{elapsed:5.1f}s  {TARGET_YAW:8.1f}  {TARGET_PITCH:8.1f}  {'N/A':>8s}  {'N/A':>8s}")
        last_print = now

    time.sleep(INTERVAL)

# 发送后等待 0.5s 看最终位置
print("\n停止发送，观察最终位置...")
time.sleep(0.5)
final = read_one_frame(ser)
if final:
    print(f"最终状态: yaw={final[1]:.2f}°  pitch={final[2]:.2f}°  mode={final[0]}")

# 回中 mode=0
print("\n发送 mode=0 停止...")
pkt0 = build_packet(0, 0, 0)
for _ in range(10):
    ser.write(pkt0)
    time.sleep(0.02)

ser.close()

print(f"\n[SUMMARY] 共发送 {tx_count} 次")
if init and final:
    dy = final[1] - init[1]
    dp = final[2] - init[2]
    print(f"yaw 变化: {init[1]:.2f}° → {final[1]:.2f}° (Δ={dy:+.2f}°)")
    print(f"pitch 变化: {init[2]:.2f}° → {final[2]:.2f}° (Δ={dp:+.2f}°)")
    if abs(dy) > 0.5 or abs(dp) > 0.5:
        print("[OK] 云台有明显转动！")
    else:
        print("[WARN] 转动幅度很小，可能需要检查 PID 参数或云台是否被卡住")
