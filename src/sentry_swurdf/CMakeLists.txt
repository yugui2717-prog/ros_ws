cmake_minimum_required(VERSION 3.8)

project(sentry_swurdf)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  meshes
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/joint_adapter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
