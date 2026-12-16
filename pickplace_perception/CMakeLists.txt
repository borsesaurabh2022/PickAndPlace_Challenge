cmake_minimum_required(VERSION 3.8)
project(pickplace_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# the library: detection, annotation, errors
ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(
  PROGRAMS
    ${PROJECT_NAME}/camera_node.py
    ${PROJECT_NAME}/perception_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# the images, found by the launch file like a map file, e.g. image:=four_objects; the tests use them too
install(
  DIRECTORY data/
  DESTINATION share/${PROJECT_NAME}/data
)

# where the package's source is: perception_node writes its results there, into the repository
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/source_dir "${CMAKE_CURRENT_SOURCE_DIR}")
install(
  FILES ${CMAKE_CURRENT_BINARY_DIR}/source_dir
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # code style with the project's rules: double quotes, 120 columns
  ament_flake8(CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/.flake8)

  ament_add_pytest_test(test_detection test/test_detection.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
  ament_add_pytest_test(test_camera test/test_camera.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
