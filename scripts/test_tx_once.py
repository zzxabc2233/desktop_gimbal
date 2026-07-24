#!/usr/bin/env python3
"""单次发信快速验证：发送 mode=1, yaw=10°, pitch=-5°，观察云台是否响应"""
import serial, struct, time

PORT, BAUD = "/dev/ttyUSB0", 115200

# 构建 VisionToGimbal 包 (29B, 角度单位: 度)
pkt = bytearray(29)
struct.pack_into('<B', pkt, 0, 0x5A)
struct.pack_into('<B', pkt, 1, 0xA5)
struct.pack_into('<B', pkt, 2, 1)        # mode=1 AUTO_AIM
struct.pack_into('<f', pkt, 3,  10.0)    # yaw=10°
struct.pack_into('<f', pkt, 7,  0.0)
struct.pack_into('<f', pkt, 11, 0.0)
struct.pack_into('<f', pkt, 15, -5.0)    # pitch=-5°
struct.pack_into('<f', pkt, 19, 0.0)
struct.pack_into('<f', pkt, 23, 0.0)
struct.pack_into('<B', pkt, 27, 0x7F)
struct.pack_into('<B', pkt, 28, 0xFE)

print(f"TX HEX: {' '.join(f'{b:02X}' for b in pkt)}")
print(f"TX: mode=1 yaw=10.0° pitch=-5.0°")

ser = serial.Serial(PORT, BAUD, timeout=0.5)
ser.reset_input_buffer()

# 先读几帧看当前状态
print("\n发送前状态:")
for i in range(3):
    buf = bytearray()
    while True:
        b = ser.read(1)
        if not b: break
        buf.append(b[0])
        if len(buf) > 43: buf = buf[-43:]
        if len(buf) == 43 and buf[41] == 0x7F and buf[42] == 0xFE:
            mode = buf[2]
            yaw, pitch = struct.unpack_from('<ff', buf, 19), struct.unpack_from('<ff', buf, 27)
            print(f"  yaw={yaw[0]:.2f}° pitch={pitch[0]:.2f}° mode={mode}")
            break

# 发送
print("\n>>> 发送指令 <<<")
ser.write(bytes(pkt))
time.sleep(0.5)

# 读响应
print("\n发送后状态 (连续5帧):")
for i in range(5):
    buf = bytearray()
    while True:
        b = ser.read(1)
        if not b: break
        buf.append(b[0])
        if len(buf) > 43: buf = buf[-43:]
        if len(buf) == 43 and buf[41] == 0x7F and buf[42] == 0xFE:
            mode = buf[2]
            yaw, pitch = struct.unpack_from('<ff', buf, 19), struct.unpack_from('<ff', buf, 27)
            print(f"  yaw={yaw[0]:.2f}° pitch={pitch[0]:.2f}° mode={mode}")
            break

ser.close()
print("\n[DONE] 观察 yaw/pitch 是否向 10°/-5° 靠近")
