cmake_minimum_required(VERSION 3.8)
project(amr_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ColorTarget.msg"
  "msg/SemanticObject.msg"
  "msg/SemanticObjectArray.msg"
  "action/Charge.action"
  "action/ExecuteMission.action"
  "msg/RobotStatus.msg"
  "msg/FleetTask.msg"
  "msg/FleetState.msg"
  "srv/SubmitTask.srv"
  "srv/CancelTask.srv"
  "srv/ReserveZone.srv"
  "srv/AgentCommand.srv"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
