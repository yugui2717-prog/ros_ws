cmake_minimum_required(VERSION 3.8)
project(navigation_serial)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ChassisStatus.msg"
  DEPENDENCIES std_msgs
)

add_library(navigation_serial_protocol STATIC src/protocol.cpp)
target_include_directories(navigation_serial_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(navigation_serial_node src/navigation_serial_node.cpp)
target_link_libraries(navigation_serial_node navigation_serial_protocol)
ament_target_dependencies(navigation_serial_node
  rclcpp std_msgs geometry_msgs nav_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(navigation_serial_node "${cpp_typesupport_target}")

install(TARGETS navigation_serial_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS scripts/serial_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(serial_bridge test/test_serial_bridge.py TIMEOUT 30)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
