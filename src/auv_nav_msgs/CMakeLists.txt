cmake_minimum_required(VERSION 3.8)
project(auv_nav_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(auv_nav_msgs
  "msg/Target.msg" "msg/TargetArray.msg"
  "msg/HydrophoneFrame.msg" "msg/PingerBearing.msg" "msg/PingerEstimate.msg"
  "msg/BallObservation.msg" "msg/BallObservationArray.msg" "msg/ManipulatorState.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
