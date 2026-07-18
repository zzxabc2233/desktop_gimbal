# tracker library
add_library(tracker_lib OBJECT
  receiver.cpp
  target.cpp
  solver.cpp
  detector.cpp
  tracker.cpp
  laser.cpp
)

# 链接依赖
target_link_libraries(tracker_lib PUBLIC tools_lib serial)
if(OpenVINO_FOUND)
  target_link_libraries(tracker_lib PUBLIC openvino::runtime)
endif()
