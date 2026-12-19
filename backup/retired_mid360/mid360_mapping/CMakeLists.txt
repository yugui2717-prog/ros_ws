cmake_minimum_required(VERSION 3.8)
project(mid360_mapping)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(projection STATIC src/projection.cpp src/scan_filter.cpp)
target_compile_features(projection PUBLIC cxx_std_17)
target_include_directories(projection PUBLIC src)
target_compile_options(projection PRIVATE -Wall -Wextra -Wpedantic)

add_executable(mid360_grid src/grid_node.cpp)
ament_target_dependencies(mid360_grid
  geometry_msgs message_filters nav2_map_server nav2_msgs nav_msgs rclcpp sensor_msgs tf2_ros)
target_link_libraries(mid360_grid projection)
install(TARGETS mid360_grid DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/save_map DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_projection test/test_projection.cpp)
  target_link_libraries(test_projection projection)
endif()

ament_package()
