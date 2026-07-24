# 桌面云台视觉追踪系统 (Desktop Gimbal)

基于 C++ 的桌面小云台自动瞄准与视觉追踪系统。核心流水线：**大恒 Galaxy 相机采集 → YOLO 目标检测 (OpenVINO) → PnP 3D 位姿解算 → EKF 卡尔曼滤波 → 串口控制云台对准**。

## 目录

- [硬件与连接](#硬件与连接)
- [软件依赖](#软件依赖)
- [项目结构](#项目结构)
- [快速开始](#快速开始)
  - [1. 安装依赖](#1-安装依赖)
  - [2. 训练模型](#2-训练模型)
  - [3. 导出模型](#3-导出模型)
  - [4. 相机标定](#4-相机标定)
  - [5. 手眼标定（可选）](#5-手眼标定可选)
  - [6. 编译](#6-编译)
  - [7. 运行](#7-运行)
- [通信协议](#通信协议)
- [配置说明](#配置说明)
- [键盘控制](#键盘控制)
- [核心算法](#核心算法)
  - [目标检测](#目标检测)
  - [PnP 位姿解算](#pnp-位姿解算)
  - [EKF 追踪](#ekf-追踪)
  - [云台控制](#云台控制)
- [追踪状态机](#追踪状态机)
- [工具说明](#工具说明)
- [常见问题](#常见问题)

---

## 硬件与连接

| 组件 | 说明 |
|------|------|
| 相机 | 大恒 Galaxy 系列（USB3.0），BAYER_RG8 格式 |
| 云台 | STM32 下位机，双轴舵机 |
| 串口 | CH340，`/dev/ttyUSB0`，115200bps |
| 目标 | 哑铃型激光接收器（红/蓝/紫 LED），物理尺寸 **7cm × 5cm** |

云台 **mode=1（Vision Control 模式）** 下，上位机发送绝对目标角度，STM32 内部 PID 驱动舵机到位。

---

## 软件依赖

| 库 | 用途 | 版本要求 |
|----|------|----------|
| CMake | 构建系统 | >= 3.16 |
| GCC / Clang | C++ 编译器 | 支持 C++17 |
| OpenCV | 视觉计算、PnP、GUI | >= 4.x |
| Eigen3 | 线性代数（矩阵/向量/四元数） | >= 3.3 |
| spdlog | 日志输出 | >= 1.x |
| fmt | 格式化字符串（spdlog 内部依赖） | >= 8.x |
| yaml-cpp | YAML 配置文件解析 | >= 0.6 |
| OpenVINO | YOLO 模型推理 | 2024.x |
| 大恒 Galaxy SDK | 工业相机采集 | 自带的 gxiapi |
| Python 3 | 模型训练/导出 | >= 3.8 |
| ultralytics | YOLO11 训练 | pip 安装 |
| nncf | OpenVINO 模型量化导出 | pip 安装 |

---

## 项目结构

```
desktop_gimbal/
├── src/                          # 入口程序
│   ├── main.cpp                  # 主程序（完整流水线）
│   ├── test_detect.cpp           # YOLO 检测测试（支持视频/相机）
│   ├── test_gimbal.cpp           # 云台串口收发测试
│   └── test_gimbal_class.cpp     # Gimbal 封装类测试
├── io/                           # I/O 模块
│   ├── gimbal.cpp/hpp            # 云台串口通信（29B 发 / 43B 收）
│   ├── galaxy/                   # 大恒 Galaxy 相机 SDK（第三方）
│   └── serial/                   # 跨平台串口库（第三方）
├── tasks/tracker/                # 核心追踪模块
│   ├── receiver.cpp/hpp          # 接收器数据结构（关键点/PnP结果）
│   ├── detector.cpp/hpp          # YOLO 检测器 + CV fallback
│   ├── solver.cpp/hpp            # PnP 解算器
│   ├── target.cpp/hpp            # 目标 EKF 状态估计
│   ├── tracker.cpp/hpp           # 追踪状态机
│   └── laser.cpp/hpp             # 激光控制器
├── tools/                        # 通用工具库
│   ├── extended_kalman_filter.cpp/hpp  # 通用 EKF（6D 状态，3D 观测）
│   ├── pid.cpp/hpp               # PID 控制器
│   ├── logger.cpp/hpp            # 日志封装
│   ├── math_tools.cpp/hpp        # 坐标变换 / 欧拉角转换
│   ├── color_switcher.hpp        # 红/蓝/紫 颜色切换
│   ├── thread_safe_queue.hpp     # 线程安全队列
│   └── ...
├── calibration/                  # 标定工具集（BUILD_CALIBRATION=OFF）
│   ├── calibrate_camera.cpp      # 相机内参标定（棋盘格）
│   ├── simple_capture.cpp        # 标定拍照工具
│   ├── capture_gimbal.cpp        # 手眼标定拍照
│   ├── calibrate_handeye_gimbal.cpp  # 手眼标定（Tsai 方法）
│   └── generate_pattern.cpp      # 生成标定板图案
├── scripts/                      # Python 工具脚本
│   ├── train_yolo11.py           # YOLO11 训练
│   ├── export_openvino.py        # 模型导出为 OpenVINO IR
│   ├── test_serial_tx.py         # 串口发信交互测试
│   └── test_serial_rx_only.py    # 串口收信监听
├── configs/                      # 配置文件
│   ├── gimbal.yaml               # 主配置（当前有效）
│   └── calibration.yaml          # 标定参数
└── CMakeLists.txt                # 构建入口
```

---

## 快速开始

### 1. 安装依赖

```bash
# 系统依赖（Ubuntu/Debian）
sudo apt install cmake g++ libopencv-dev libeigen3-dev \
                 libspdlog-dev libfmt-dev libyaml-cpp-dev

# OpenVINO（从 Intel 官网下载或 pip 安装 runtime）
# 安装在 /opt/intel/openvino_2024.6.0

# Python 依赖
pip install ultralytics openvino nncf
```

### 2. 训练模型

准备数据集，目录结构：

```
dataset_merged/
├── images/train/    # 训练图片
├── images/val/      # 验证图片
├── labels/train/    # YOLO 格式标注
└── labels/val/
```

训练命令：

```bash
# 编辑 scripts/data_merged.yaml 配置类别和路径
python scripts/train_yolo11.py
```

**类别映射**：`0=blue, 1=purple, 2=red`（与代码中 [receiver.cpp](tasks/tracker/receiver.cpp) 一致）。

训练完成后会在 `runs/` 下生成 `best.pt`，复制到项目根目录：

```bash
cp runs/train/exp/weights/best.pt export/
```

### 3. 导出模型

```bash
python scripts/export_openvino.py
```

生成 `export/best.xml` 和 `export/best.bin`，主程序加载 `best.xml`。

### 4. 相机标定

```bash
# 编译标定工具（仅需要时）
cmake -B build -DBUILD_CALIBRATION=ON
cmake --build build -j4

# 拍照（棋盘格标定板，保存到 assets/calib_images/）
./build/simple_capture

# 计算内参
./build/calibrate_camera

# 查看结果（configs/calibration.yaml），复制到 configs/gimbal.yaml
```

### 5. 手眼标定（可选）

手眼标定用于计算相机与云台之间的旋转平移关系（外参）。如果只用闭环控制（`gimbal_angle + camera_delta`），可以跳过。

```bash
# 拍照（自动记录云台四元数到 assets/img_handeye/）
./build/capture_gimbal

# 计算外参（Tsai 方法）
./build/calibrate_handeye_gimbal

# 将结果 R_camera2gimbal / t_camera2gimbal 填入 configs/gimbal.yaml
```

### 6. 编译

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
```

**重要**：标定工具与主程序互斥编译：
- 主程序：`-DBUILD_CALIBRATION=OFF`（默认）
- 标定工具：`-DBUILD_CALIBRATION=ON`

### 7. 运行

```bash
# 主程序
./build/desktop_gimbal

# 仅检测测试（不需要硬件，支持视频文件/USB相机/大恒相机）
./build/test_detect

# 云台串口测试
./build/test_gimbal
```

运行前确保：
- 云台串口已连接（`/dev/ttyUSB0`）
- 大恒相机已连接
- `export/best.xml` 模型文件存在
- `configs/gimbal.yaml` 配置正确（内参 + 外参）

---

## 通信协议

### 下行：上位机 → STM32（VisionToGimbal，29 字节）

| 偏移 | 长度 | 字段 | 说明 |
|------|------|------|------|
| 0 | 2 | head | 帧头 `0x5A 0xA5` |
| 2 | 1 | mode | 0=IDLE, 1=Vision Control |
| 3 | 4 | yaw | 绝对目标 yaw 角度（度，float） |
| 7 | 4 | yaw_vel | yaw 角速度（度/s） |
| 11 | 4 | yaw_acc | yaw 角加速度 |
| 15 | 4 | pitch | 绝对目标 pitch 角度（度，float） |
| 19 | 4 | pitch_vel | pitch 角速度（度/s） |
| 23 | 4 | pitch_acc | pitch 角加速度 |
| 27 | 2 | tail | 帧尾 `0x7F 0xFE` |

### 上行：STM32 → 上位机（GimbalToVision，43 字节）

| 偏移 | 长度 | 字段 | 说明 |
|------|------|------|------|
| 0 | 2 | head | 帧头 `0x5A 0xA5` |
| 2 | 1 | mode | 当前模式 |
| 3 | 16 | q[4] | IMU 四元数（w,x,y,z） |
| 19 | 4 | yaw | 当前 yaw（度，float） |
| 23 | 4 | yaw_vel | yaw 角速度（度/s） |
| 27 | 4 | pitch | 当前 pitch（度，float） |
| 31 | 4 | pitch_vel | pitch 角速度（度/s） |
| 35 | 4 | bullet_speed | 弹速（预留） |
| 39 | 2 | bullet_count | 弹量（预留） |
| 41 | 2 | tail | 帧尾 `0x7F 0xFE` |

> 上位机代码中所有角度统一使用**弧度**，收发时自动做 度 ↔ 弧度 转换。

---

## 配置说明

主配置文件 `configs/gimbal.yaml`：

```yaml
# ---- 相机内参（标定获得） ----
camera_matrix: [1286.838, 0, 655.293, 0, 1286.175, 499.662, 0, 0, 1]
distort_coeffs: [-0.07509, 0.12460, -0.00154, 0.00061, 0]

# ---- 手眼标定外参（相机 → 云台） ----
R_camera2gimbal: [0.036089, 0.040514, 0.998527, -0.999285, 0.012751, 0.035599,
                  -0.011290, -0.999098, 0.040945]
t_camera2gimbal: [0.034500, -0.001208, 0.016355]

# ---- 相机 ----
camera_exposure_ms: 10.0    # 曝光时间（ms）
camera_gain: 20.0           # 增益（dB）

# ---- 云台串口 ----
com_port: "/dev/ttyUSB0"

# ---- 追踪器 ----
tracker:
  min_detect_confirm: 3    # 连续检测 N 帧确认锁定
  max_lost_frames: 30      # 连续丢帧 > N 进入 LOST
  max_lost_timeout: 90     # LOST 超时进入 SEARCHING

# ---- 激光（可选） ----
laser_pitch_offset: 0.0
laser_yaw_offset: 0.0
laser_tolerance: 2.0       # 瞄准容差（度）
laser_min_distance: 0.5    # 最小射击距离（m）
laser_max_distance: 10.0   # 最大射击距离（m）
laser_cool_down_ms: 100    # 冷却时间
laser_active: true
```

---

## 键盘控制

| 按键 | 功能 |
|------|------|
| **R** | 追踪红色目标 |
| **B** | 追踪蓝色目标 |
| **P** | 追踪紫色目标 |
| **空格** | 暂停 / 恢复追踪 |
| **L** | 开关激光瞄准 |
| **Q / ESC** | 退出程序 |

画面左上角会显示当前追踪颜色和状态指示。

---

## 核心算法

### 目标检测

[detector.cpp](tasks/tracker/detector.cpp) 使用 OpenVINO 运行 YOLO11 模型：

1. **预处理**：BGR → letterbox 缩放至 640×640 → RGB float32 归一化
2. **推理**：在 CPU 上以 LATENCY 模式运行
3. **后处理**：NMS 筛选，将 letterbox 坐标逆变换回原图分辨率
4. **降级方案**：YOLO 未检测到时，使用传统 CV（CLAHE + Otsu 阈值 + 凸性缺陷）查找暗色矩形

YOLO 输出的边界框四角作为 PnP 的 4 个 2D 关键点输入。

### PnP 位姿解算

[solver.cpp](tasks/tracker/solver.cpp) 使用 `cv::solvePnP`（SOLVEPNP_IPPE）计算目标在相机坐标系下的 3D 位置：

- **3D 模型**：4 个角点构成的矩形，对应接收器外接矩形的物理尺寸（7cm × 5cm）
- **2D 点**：YOLO 检测框的 4 个角点（或 CV fallback 提取的旋转矩形角点）
- **输出**：`xyz_in_camera`（相机坐标系）和 `xyz_in_gimbal`（云台坐标系，经外参变换）

### EKF 追踪

[target.cpp](tasks/tracker/target.cpp) 使用 6 维扩展卡尔曼滤波器：

- **状态**：`[x, vx, y, vy, z, vz]`（3D 位置 + 速度，相机坐标系）
- **观测**：PnP 解算的 `[x, y, z]`
- **模型**：CV（匀速）模型
- **噪声**：过程噪声 Q=0.01，观测噪声 R=0.01 (1cm²)

> **注意**：EKF 当前仅用于运动预测和显示，不参与角度计算。角度计算直接使用原始 PnP 结果以避免 EKF 滞后导致的控制不稳定。

### 云台控制

[tracker.cpp](tasks/tracker/tracker.cpp) 使用闭环 P 控制器计算云台目标角度：

```
delta_yaw   = atan2(x_cam, z_cam)        # 相机坐标系下目标水平偏移角
delta_pitch = atan2(-y_cam, sqrt(x²+z²)) # 相机坐标系下目标垂直偏移角

target_yaw   = gimbal_yaw   - Kp_yaw   * delta_yaw
target_pitch = gimbal_pitch + Kp_pitch * delta_pitch
```

- **Kp_yaw = 0.6**：降低水平方向超调
- **Kp_pitch = 1.0**：垂直 delta 通常较小，需全量驱动以突破 STM32 死区
- `gimbal_yaw` 和 `gimbal_pitch` 由云台串口实时回传

> 正负号约定：云台 yaw 正值 = 左转，相机 x 正值 = 图像右侧。`-` 号匹配此约定，经用户实测验证。

---

## 追踪状态机

[tracker.cpp](tasks/tracker/tracker.cpp) 实现三态追踪：

```
SEARCHING ──(连续检测到 N 帧)──> TRACKING
TRACKING  ──(连续丢帧 > 30)──>  LOST
LOST      ──(超时 > 90 帧)──>   SEARCHING
LOST      ──(重新检测到)──>      TRACKING (re-acquired)
```

- **SEARCHING**：等待目标出现，不发送指令
- **TRACKING**：正常追踪，有检测时更新角度，丢帧时保持最后指令
- **LOST**：保持最后指令 + 小幅左右扫描，超时后回到 SEARCHING

---

## 工具说明

| 工具 | 路径 | 用途 |
|------|------|------|
| 主程序 | `src/main.cpp` | 完整流水线 |
| 检测测试 | `src/test_detect.cpp` | 测试 YOLO 检测（无需硬件） |
| 云台测试 | `src/test_gimbal.cpp` | 串口收发测试 |
| 内参标定 | `calibration/calibrate_camera.cpp` | 棋盘格标定 |
| 手眼标定 | `calibration/calibrate_handeye_gimbal.cpp` | Tsai 方法外参标定 |
| 串口测试 | `scripts/test_serial_tx.py` | Python 交互式发信 |
| 串口监听 | `scripts/test_serial_rx_only.py` | Python 收信监听 |

---

## 常见问题

### 云台不动 / 角度不对

1. 确认串口连接：`ls /dev/ttyUSB*`
2. 确认云台工作在 Vision Control 模式（mode=1）
3. 先用 `./build/test_gimbal` 测试基本收发
4. 检查日志中 `gimbal=` 和 `cmd=` 的值，如果 gimbal 卡在某个限位值（如 ±50°），是 STM32 固件的软件限位

### 追踪乱转 / 对不准

1. 确认相机内参是最新标定的结果（`configs/gimbal.yaml`）
2. 观察 `[PnP] raw_xyz=...` 日志，z 应该在 0.2~1.0m 范围
3. 如果 z 异常小（< 0.05m），检查 YOLO 检测框是否过大，或接收器 3D 模型尺寸是否匹配
4. 确保接收器物理尺寸确实是 **7cm × 5cm**（哑铃型外接矩形）

### 编译失败

- 标定工具与主程序不能同时编译：标定需要 `-DBUILD_CALIBRATION=ON`，主程序需要 `OFF`（默认）
- OpenVINO 未找到：检查 `/opt/intel/openvino_*/runtime/cmake`，或设置 `-DOpenVINO_DIR=...`
- 大恒 Galaxy SDK 头文件：确保 `io/galaxy/include/` 目录完整

### 画面太暗 / 太亮

修改 `configs/gimbal.yaml` 中的 `camera_exposure_ms` 和 `camera_gain`：
- 增大曝光时间让画面更亮，但会降低帧率
- 增益过高会增加噪点

### 系统卡死

- 减少编译并行度：`cmake --build build -j2`
- 关闭其他占用 CPU 的程序
- OpenVINO 推理是 CPU 密集型，可考虑调整 `ov::hint::PerformanceMode`

---

## License

内部项目，仅供学习与研究使用。
