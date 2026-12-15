cmake_minimum_required(VERSION 3.8)
project(tb4_health_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(irobot_create_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)

add_executable(scan_health_node src/scan_health_node.cpp)
ament_target_dependencies(scan_health_node
  rclcpp
  sensor_msgs
  diagnostic_msgs
  diagnostic_updater
)

add_executable(tb4_health_node src/tb4_health_node.cpp)
ament_target_dependencies(tb4_health_node
  rclcpp
  sensor_msgs
  nav_msgs
  irobot_create_msgs
  diagnostic_msgs
  diagnostic_updater
)

install(TARGETS
  scan_health_node
  tb4_health_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/run_fault_verification.py
  scripts/verify_qos_mismatch.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
