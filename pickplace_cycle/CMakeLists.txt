cmake_minimum_required(VERSION 3.8)
project(pickplace_cycle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pickplace_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)

set(dependencies
  ament_index_cpp
  behaviortree_cpp
  geometry_msgs
  pickplace_msgs
  rclcpp
  rclcpp_action
  std_msgs
)

include_directories(include)

# the steps of the tree, each a plugin that cycle_node loads by name
set(action_plugins get_pick_targets wait_for_part target_poses move_to gripper raise_alarm)
set(condition_plugins holds_part last_error_is estop_released)
foreach(plugin ${action_plugins})
  add_library(pickplace_${plugin}_action_bt_node SHARED plugins/action/${plugin}.cpp)
  list(APPEND plugin_libs pickplace_${plugin}_action_bt_node)
endforeach()
foreach(plugin ${condition_plugins})
  add_library(pickplace_${plugin}_condition_bt_node SHARED plugins/condition/${plugin}.cpp)
  list(APPEND plugin_libs pickplace_${plugin}_condition_bt_node)
endforeach()
foreach(bt_plugin ${plugin_libs})
  ament_target_dependencies(${bt_plugin} ${dependencies})
  target_compile_definitions(${bt_plugin} PRIVATE BT_PLUGIN_EXPORT)
endforeach()

add_executable(cycle_node src/cycle_node.cpp)
ament_target_dependencies(cycle_node ${dependencies})

install(
  TARGETS ${plugin_libs}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS cycle_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY include/
  DESTINATION include/
)
install(
  DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # code style of the launch file and the test, with the project's rules
  ament_flake8(CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/.flake8)

  # the brief's tests: a successful cycle, a failed grip and an emergency stop, without hardware
  ament_add_pytest_test(test_cycle test/test_cycle.py TIMEOUT 120)
endif()

ament_export_include_directories(include)
ament_export_libraries(${plugin_libs})
ament_export_dependencies(${dependencies})
ament_package()
