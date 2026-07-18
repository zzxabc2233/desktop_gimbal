# io library
add_subdirectory(serial)

add_library(io_lib OBJECT
  camera.cpp
  gimbal.cpp
  galaxy/galaxy.cpp
)

# Galaxy SDK
target_include_directories(io_lib PUBLIC galaxy/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io_lib PUBLIC galaxy/lib/x86_64)
else()
  message(FATAL_ERROR "Galaxy camera only supports x86_64 architecture!")
endif()

# 链接串口库
target_link_libraries(io_lib PUBLIC serial gxiapi)
