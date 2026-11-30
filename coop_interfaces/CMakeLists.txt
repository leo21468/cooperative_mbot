cmake_minimum_required(VERSION 3.8)
project(coop_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetObservation.msg"
  "msg/TaskBid.msg"
  "msg/TaskAssignment.msg"
  "msg/RobotStatus.msg"
  "msg/Waypoint.msg"
  "srv/GoTo.srv"
  "srv/AddTarget.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
