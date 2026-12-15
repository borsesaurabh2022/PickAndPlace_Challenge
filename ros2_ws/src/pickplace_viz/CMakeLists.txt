cmake_minimum_required(VERSION 3.8)
project(pickplace_viz)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pickplace_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rviz_common REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(dependencies
  action_msgs
  geometry_msgs
  pickplace_msgs
  pluginlib
  rclcpp
  rclcpp_action
  rviz_common
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)

# Qt's moc reads the headers too, for the signals and slots
set(CMAKE_AUTOMOC ON)

# the cell panel, loaded by RViz as a plugin
add_library(${PROJECT_NAME} SHARED
  src/calibration_tab.cpp
  src/cell_panel.cpp
  src/cycle_tab.cpp
  src/cycle_view.cpp
  src/perception_tab.cpp
  src/pose_view.cpp
  include/${PROJECT_NAME}/calibration_tab.hpp
  include/${PROJECT_NAME}/cell_panel.hpp
  include/${PROJECT_NAME}/cycle_tab.hpp
  include/${PROJECT_NAME}/perception_tab.hpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})
target_link_libraries(${PROJECT_NAME} Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY include/
  DESTINATION include/
)
install(
  DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})
ament_package()
