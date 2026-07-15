# io library
add_subdirectory(serial)

add_library(io_lib OBJECT
  camera.cpp
  gimbal.cpp
)

# 链接串口库
target_link_libraries(io_lib PUBLIC serial)
