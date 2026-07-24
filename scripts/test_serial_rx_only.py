#!/usr/bin/env python3
"""
串口纯收信安全测试 - 只读不写，绝不发送任何数据
协议: 波特率 115200, 帧头 0x5A 0xA5, 帧尾 0x7F 0xFE
GimbalToVision: 43 字节
"""
import serial
import struct
import time
import sys

PORT = "/dev/ttyUSB0"
BAUD = 115200
TIMEOUT_S = 5  # 总运行时间
PKT_SIZE = 43

def main():
    print(f"[INFO] 打开 {PORT} @ {BAUD}（纯收信，不发送）")
    try:
        ser = serial.Serial(
            port=PORT,
            baudrate=BAUD,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.5  # 每次读超时 0.5s
        )
    except Exception as e:
        print(f"[ERROR] 无法打开串口: {e}")
        return 1

    ser.reset_input_buffer()
    print(f"[INFO] 串口已打开，监听 {TIMEOUT_S} 秒...\n")

    frame_count = 0
    byte_count = 0
    start_time = time.time()
    buf = bytearray()

    try:
        while time.time() - start_time < TIMEOUT_S:
            # 逐字节读，找到帧头 0x5A 0xA5
            b = ser.read(1)
            if not b:
                continue
            byte_count += 1

            if len(buf) == 0:
                if b[0] == 0x5A:
                    buf.append(b[0])
                continue

            if len(buf) == 1:
                if b[0] == 0xA5:
                    buf.append(b[0])
                else:
                    buf.clear()
                    if b[0] == 0x5A:
                        buf.append(b[0])
                continue

            # 收集剩余 41 字节
            buf.append(b[0])
            if len(buf) < PKT_SIZE:
                continue

            # 收满 43 字节，检查帧尾
            if buf[41] == 0x7F and buf[42] == 0xFE:
                frame_count += 1
                # 解析字段（按 GimbalToVision 结构体）
                mode = buf[2]
                # float 字段偏移（little-endian）:
                # q[4] @ 3, yaw @ 19, yaw_vel @ 23, pitch @ 27, pitch_vel @ 31
                q = struct.unpack_from('<4f', buf, 3)
                yaw, yaw_vel = struct.unpack_from('<ff', buf, 19)
                pitch, pitch_vel = struct.unpack_from('<ff', buf, 27)
                bullet_speed = struct.unpack_from('<f', buf, 35)[0]
                bullet_count = struct.unpack_from('<H', buf, 39)[0]

                hex_str = ' '.join(f'{x:02X}' for x in buf)
                print(f"[PKT #{frame_count}] {hex_str}")
                print(f"  mode={mode} yaw={yaw:.2f}° pitch={pitch:.2f}° "
                      f"yaw_vel={yaw_vel:.2f}°/s pitch_vel={pitch_vel:.2f}°/s "
                      f"bullet_spd={bullet_speed:.1f} bullet_cnt={bullet_count}")
                print(f"  quat=[{q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}, {q[3]:.4f}]")
                print()
            else:
                # 帧尾不匹配，打印原始 hex 供排查
                hex_str = ' '.join(f'{x:02X}' for x in buf)
                print(f"[RAW] 帧尾不匹配: {hex_str}")

            buf.clear()

    except KeyboardInterrupt:
        print("\n[INFO] 用户中断")
    except Exception as e:
        print(f"[ERROR] {e}")
        return 1
    finally:
        ser.close()
        elapsed = time.time() - start_time

    print(f"\n[DONE] 运行 {elapsed:.1f}s, 收到 {byte_count} 字节, 完整帧 {frame_count} 个")
    if frame_count == 0:
        print("[WARN] 未收到任何有效帧！可能原因:")
        print("  1. 云台端未上电或未运行")
        print("  2. RX/TX 引脚接反了（试试交换 RX/TX）")
        print("  3. GND 未共地")
        print("  4. 波特率不匹配")
    else:
        print("[OK] 收信正常！串口通信链路已确认可用。")
    return 0

if __name__ == "__main__":
    sys.exit(main())
