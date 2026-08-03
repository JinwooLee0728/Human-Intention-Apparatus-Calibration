cmake_minimum_required(VERSION 3.8)
project(load_cell_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SensorSample.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(sensor_node src/sensor_node.cpp)
ament_target_dependencies(sensor_node rclcpp std_msgs std_srvs)
target_link_libraries(sensor_node "${cpp_typesupport_target}")

add_executable(recorder_node src/recorder_node.cpp)
ament_target_dependencies(recorder_node rclcpp std_msgs std_srvs geometry_msgs)
target_link_libraries(recorder_node "${cpp_typesupport_target}")

add_executable(keyboard_node src/keyboard_node.cpp)
ament_target_dependencies(keyboard_node rclcpp std_msgs std_srvs)

install(TARGETS
  sensor_node
  recorder_node
  keyboard_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/visualizer_node.py
  scripts/fit_calibration.py
  scripts/validate_calibration.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()