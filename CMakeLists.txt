cmake_minimum_required(VERSION 3.16)

project(desktop_gimbal VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

# ---- 子目录 ----
add_subdirectory(tools)
add_subdirectory(io)
add_subdirectory(tasks/tracker)

# ---- 主程序 ----
add_executable(desktop_gimbal src/main.cpp)

target_link_libraries(desktop_gimbal
  ${OpenCV_LIBS}
  fmt::fmt
  yaml-cpp
  tracker_lib
  io_lib
  tools_lib
)

# ---- 标定工具 (可选) ----
option(BUILD_CALIBRATION "Build calibration tools" OFF)
if(BUILD_CALIBRATION)
  add_executable(calibrate_camera calibration/calibrate_camera.cpp)
  target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib)

  add_executable(capture calibration/capture.cpp)
  target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt tools_lib io_lib)

  add_executable(usb_capture calibration/usb_capture.cpp)
  target_link_libraries(usb_capture ${OpenCV_LIBS} fmt::fmt)

  add_executable(capture_gimbal calibration/capture_gimbal.cpp)
  target_link_libraries(capture_gimbal ${OpenCV_LIBS} fmt::fmt tools_lib io_lib)

  add_executable(calibrate_handeye_gimbal calibration/calibrate_handeye_gimbal.cpp)
  target_link_libraries(calibrate_handeye_gimbal ${OpenCV_LIBS} fmt::fmt yaml-cpp tools_lib)

  add_executable(generate_pattern calibration/generate_pattern.cpp)
  target_link_libraries(generate_pattern ${OpenCV_LIBS} fmt::fmt yaml-cpp)
endif()
