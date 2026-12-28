cmake_minimum_required(VERSION 3.8)
project(runtime_analysis_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CallbackStats.msg"
  "msg/FrameEvent.msg"
  "msg/FrameEventBatch.msg"
  DEPENDENCIES builtin_interfaces
)

ament_package()
