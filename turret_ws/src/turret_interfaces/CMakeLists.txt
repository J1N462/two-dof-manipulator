cmake_minimum_required(VERSION 3.8)
project(turret_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TurretCommand.msg"
  "msg/TurretStatus.msg"
  "msg/MissionState.msg"
  "msg/AimSolution.msg"
  "msg/SafetyStatus.msg"
  "action/EngageFire.action"
  DEPENDENCIES std_msgs action_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
