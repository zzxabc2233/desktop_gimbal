#!/usr/bin/env python3
"""大角度连续发信测试：yaw=30°, pitch=-15°, 200Hz"""
import serial, struct, time

PORT, BAUD = "/dev/ttyUSB0", 115200
TARGET_YAW = 30.0
TARGET_PITCH = -15.0
DURATION = 5.0
INTERVAL = 0.005  # 200Hz

def build_packet(mode, yaw_deg, pitch_deg):
    pkt = bytearray(29)
    pkt[0], pkt[1], pkt[2] = 0x5A, 0xA5, mode
    struct.pack_into('<f', pkt, 3,  yaw_deg)
    struct.pack_into('<f', pkt, 15, pitch_deg)
    pkt[27], pkt[28] = 0x7F, 0xFE
    return bytes(pkt)

def read_frame(ser, timeout=0.15):
    buf, deadline = bytearray(), time.time() + timeout
    while time.time() < deadline:
        b = ser.read(1)
        if not b: continue
        if len(buf) == 0:
            if b[0] == 0x5A: buf.append(b[0])
        elif len(buf) == 1:
            if b[0] == 0xA5: buf.append(b[0])
            else: buf.clear()
        else:
            buf.append(b[0])
            if len(buf) >= 43:
                if buf[41] == 0x7F and buf[42] == 0xFE:
                    mode = buf[2]
                    yaw = struct.unpack_from('<f', buf, 19)[0]
                    pitch = struct.unpack_from('<f', buf, 27)[0]
                    return mode, yaw, pitch
                buf.clear()
    return None

ser = serial.Serial(PORT, BAUD, timeout=0.01)
ser.reset_input_buffer()

# 初始状态
init = read_frame(ser)
if init:
    print(f"初始状态: mode={init[0]} yaw={init[1]:.2f}° pitch={init[2]:.2f}°")
else:
    init = read_frame(ser)
    if init:
        print(f"初始状态(重试): mode={init[0]} yaw={init[1]:.2f}° pitch={init[2]:.2f}°")

print(f"\n发送: mode=1 yaw={TARGET_YAW}° pitch={TARGET_PITCH}° @200Hz x {DURATION}s")
print(f"{'秒':>5s}  {'RX yaw':>8s}  {'RX pitch':>8s}  {'mode':>4s}  {'Δyaw':>8s}")
print("-" * 52)

pkt1 = build_packet(1, TARGET_YAW, TARGET_PITCH)
pkt2 = build_packet(2, TARGET_YAW, TARGET_PITCH)  # mode=2 也试试

start = time.time()
last_print = 0
using_mode = 1

while time.time() - start < DURATION:
    # 前 1.5s 用 mode=1, 之后用 mode=2
    if time.time() - start > 1.5:
        using_mode = 2
    pkt = pkt1 if using_mode == 1 else pkt2
    ser.write(pkt)

    now = time.time()
    if now - last_print >= 0.25:
        elapsed = now - start
        rx = read_frame(ser)
        if rx:
            dy = rx[1] - init[1] if init else 0
            print(f"{elapsed:4.1f}s  {rx[1]:8.2f}  {rx[2]:8.2f}  {rx[0]:4d}  {dy:+7.2f}")
        else:
            print(f"{elapsed:4.1f}s  {'N/A':>8s}  {'N/A':>8s}  {'?':>4s}")
        last_print = now

    time.sleep(INTERVAL)

# 停止
print("\n停止发送，等 0.5s 看最终位置...")
time.sleep(0.5)
final = read_frame(ser)
if final:
    print(f"最终: mode={final[0]} yaw={final[1]:.2f}° pitch={final[2]:.2f}°")

# 回 mode=0
pkt0 = build_packet(0, 0, 0)
for _ in range(20):
    ser.write(pkt0)
    time.sleep(0.01)

ser.close()

if init and final:
    dy = final[1] - init[1]
    dp = final[2] - init[2]
    print(f"\nyaw: {init[1]:.2f}° → {final[1]:.2f}° (Δ={dy:+.2f}°)")
    print(f"pitch: {init[2]:.2f}° → {final[2]:.2f}° (Δ={dp:+.2f}°)")
    if abs(dy) > 3 or abs(dp) > 3:
        print("[OK] 云台有明显大角度转动")
    elif abs(dy) > 0.5:
        print("[WARN] 有小幅度转动，可能 PID 参数保守")
    else:
        print("[FAIL] 基本没动，固件层面有阻塞")
