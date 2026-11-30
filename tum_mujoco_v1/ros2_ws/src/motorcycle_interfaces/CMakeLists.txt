cmake_minimum_required(VERSION 3.8)
project(motorcycle_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SpeedState.msg"
  "msg/SpeedCommand.msg"
  "msg/SteeringCommand.msg"
  "msg/SafetyHeartbeat.msg"
  "msg/SafetyState.msg"
  "msg/SupportWheelCommand.msg"
  "msg/SupportWheelPosition.msg"
  "msg/SupportWheelStatus.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
