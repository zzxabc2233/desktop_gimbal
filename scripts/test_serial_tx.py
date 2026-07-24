#!/usr/bin/env python3
"""
串口发信测试 + 同时监听收信
协议: VisionToGimbal 29字节, yaw/pitch 单位为 度 (DEGREES)
"""
import serial
import struct
import time
import sys
import threading

PORT = "/dev/ttyUSB0"
BAUD = 115200

# VisionToGimbal 结构体 (29 bytes, little-endian)
# head[2] mode[1] yaw[4] yaw_vel[4] yaw_acc[4] pitch[4] pitch_vel[4] pitch_acc[4] tail[2]

def build_packet(mode, yaw_deg, pitch_deg):
    """构建 29 字节发送包，角度单位为度"""
    buf = bytearray(29)
    struct.pack_into('<B', buf, 0, 0x5A)
    struct.pack_into('<B', buf, 1, 0xA5)
    struct.pack_into('<B', buf, 2, mode)
    struct.pack_into('<f', buf, 3,  yaw_deg)
    struct.pack_into('<f', buf, 7,  0.0)   # yaw_vel
    struct.pack_into('<f', buf, 11, 0.0)   # yaw_acc
    struct.pack_into('<f', buf, 15, pitch_deg)
    struct.pack_into('<f', buf, 19, 0.0)   # pitch_vel
    struct.pack_into('<f', buf, 23, 0.0)   # pitch_acc
    struct.pack_into('<B', buf, 27, 0x7F)
    struct.pack_into('<B', buf, 28, 0xFE)
    return bytes(buf)

def parse_rx(buf):
    """解析 43 字节接收包"""
    mode = buf[2]
    yaw, yaw_vel = struct.unpack_from('<ff', buf, 19)
    pitch, pitch_vel = struct.unpack_from('<ff', buf, 27)
    return mode, yaw, yaw_vel, pitch, pitch_vel

def main():
    print(f"[INFO] 打开 {PORT} @ {BAUD}")
    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    # RX 线程
    rx_data = {"mode": 0, "yaw": 0.0, "pitch": 0.0, "frames": 0}
    stop_rx = threading.Event()

    def rx_thread():
        buf = bytearray()
        while not stop_rx.is_set():
            b = ser.read(1)
            if not b: continue

            if len(buf) == 0:
                if b[0] == 0x5A: buf.append(b[0])
                continue
            if len(buf) == 1:
                if b[0] == 0xA5: buf.append(b[0])
                else: buf.clear(); continue
                continue
            buf.append(b[0])
            if len(buf) < 43: continue
            if buf[41] == 0x7F and buf[42] == 0xFE:
                mode, yaw, yaw_vel, pitch, pitch_vel = parse_rx(buf)
                rx_data["mode"] = mode
                rx_data["yaw"] = yaw
                rx_data["pitch"] = pitch
                rx_data["frames"] += 1
            buf.clear()

    t = threading.Thread(target=rx_thread, daemon=True)
    t.start()

    time.sleep(0.5)
    print(f"[INFO] 初始状态: mode={rx_data['mode']} yaw={rx_data['yaw']:.2f}° pitch={rx_data['pitch']:.2f}°")
    print()
    print("=" * 60)
    print("  发信测试 — 向云台发送目标角度（单位：度）")
    print("  命令: 输入 yaw pitch mode，如 '10 -5 1'")
    print("  快捷: w=上 s=下 a=左 d=右 (±10°)")
    print("  q=退出")
    print("=" * 60)

    def send_and_show(mode, yaw, pitch):
        pkt = build_packet(mode, yaw, pitch)
        hex_str = ' '.join(f'{b:02X}' for b in pkt)
        print(f"\n[TX] mode={mode} yaw={yaw:.1f}° pitch={pitch:.1f}°")
        print(f"     HEX: {hex_str}")
        ser.write(pkt)
        time.sleep(0.3)
        print(f"[RX] mode={rx_data['mode']} yaw={rx_data['yaw']:.2f}° pitch={rx_data['pitch']:.2f}° (收到 {rx_data['frames']} 帧)")

    try:
        while True:
            cmd = input("> ").strip()
            if not cmd: continue

            if cmd == 'q':
                break
            elif cmd == 'w':
                send_and_show(1, 0, -10)
            elif cmd == 's':
                send_and_show(1, 0, 10)
            elif cmd == 'a':
                send_and_show(1, -10, 0)
            elif cmd == 'd':
                send_and_show(1, 10, 0)
            else:
                parts = cmd.split()
                if len(parts) >= 2:
                    try:
                        yaw = float(parts[0])
                        pitch = float(parts[1])
                        mode = int(parts[2]) if len(parts) >= 3 else 1
                        send_and_show(mode, yaw, pitch)
                    except ValueError:
                        print("[ERROR] 格式: yaw pitch [mode]")
                else:
                    print("[ERROR] 格式: yaw pitch [mode]  或 w/s/a/d/q")

    except KeyboardInterrupt:
        print("\n[INFO] 中断")

    stop_rx.set()
    ser.close()
    print("[DONE]")

if __name__ == "__main__":
    main()
