cmake_minimum_required(VERSION 3.8)
project(pickplace_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/Alarm.msg"
  "msg/ErrorCodes.msg"
  "msg/DetectedPart.msg"
  "msg/PickTarget.msg"
  "msg/PickTargets.msg"
  "msg/RobotState.msg"
)

set(srv_files
  "srv/DetectParts.srv"
  "srv/GetPickTargets.srv"
  "srv/Gripper.srv"
  "srv/PixelToRobot.srv"
)

set(action_files
  "action/MoveTo.action"
  "action/RunCycle.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
