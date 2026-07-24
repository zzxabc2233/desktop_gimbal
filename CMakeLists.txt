cmake_minimum_required(VERSION 3.16)

project(desktop_gimbal VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# RPATH: 让程序能找到 libgxiapi.so
set(CMAKE_BUILD_RPATH "${CMAKE_SOURCE_DIR}/io/galaxy/lib/x86_64")
set(CMAKE_INSTALL_RPATH "${CMAKE_SOURCE_DIR}/io/galaxy/lib/x86_64")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
add_link_options("LINKER:--disable-new-dtags")

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

# ---- 依赖 ----
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)

# OpenVINO (可选，用于 YOLO 推理)
find_package(OpenVINO QUIET)
if(NOT OpenVINO_FOUND)
  # 尝试常见安装路径
  list(APPEND CMAKE_PREFIX_PATH
    /opt/intel/openvino_2024.6.0/runtime/cmake
    /opt/intel/openvino_2024/runtime/cmake
    /opt/intel/openvino/runtime/cmake)
  find_package(OpenVINO QUIET)
endif()

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

# ---- 子目录 ----
add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/tracker)

# ---- 主程序 ----
add_executable(desktop_gimbal src/main.cpp)

target_link_directories(desktop_gimbal PRIVATE io/galaxy/lib/x86_64)
target_link_libraries(desktop_gimbal
  ${OpenCV_LIBS}
  fmt::fmt
  yaml-cpp
  tracker_lib
  io_lib
  tools_lib
  gxiapi
)

# ---- 标定工具 (可选) ----
option(BUILD_CALIBRATION "Build calibration tools" OFF)
if(BUILD_CALIBRATION)
  add_executable(calibrate_camera calibration/calibrate_camera.cpp)
  target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib)

  # 拍照：只用相机（相机内参标定）
  add_executable(simple_capture calibration/simple_capture.cpp)
  target_link_directories(simple_capture PRIVATE io/galaxy/lib/x86_64)
  target_link_libraries(simple_capture ${OpenCV_LIBS} fmt::fmt tools_lib io_lib gxiapi yaml-cpp)

  # 拍照：相机 + 云台四元数（手眼标定）
  add_executable(capture_gimbal calibration/capture_gimbal.cpp)
  target_link_directories(capture_gimbal PRIVATE io/galaxy/lib/x86_64)
  target_link_libraries(capture_gimbal ${OpenCV_LIBS} fmt::fmt tools_lib io_lib gxiapi yaml-cpp)

  add_executable(calibrate_handeye_gimbal calibration/calibrate_handeye_gimbal.cpp)
  target_link_libraries(calibrate_handeye_gimbal ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib)

  add_executable(generate_pattern calibration/generate_pattern.cpp)
  target_link_libraries(generate_pattern ${OpenCV_LIBS} fmt::fmt yaml-cpp)
endif()

# ---- 纯检测测试 (无需硬件) ----
add_executable(test_detect src/test_detect.cpp)
target_link_directories(test_detect PRIVATE io/galaxy/lib/x86_64)
target_link_libraries(test_detect ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib serial tracker_lib io_lib gxiapi)

# ---- 云台串口测试 ----
add_executable(test_gimbal src/test_gimbal.cpp)
target_link_libraries(test_gimbal ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib serial)

# gimbal 类版测试
add_executable(test_gclass src/test_gimbal_class.cpp)
target_link_directories(test_gclass PRIVATE io/galaxy/lib/x86_64)
target_link_libraries(test_gclass ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib serial io_lib gxiapi)
