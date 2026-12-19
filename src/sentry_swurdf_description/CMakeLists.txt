cmake_minimum_required(VERSION 3.8)
project(sentry_swurdf_description)
find_package(ament_cmake REQUIRED)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo.dsv.in")
install(DIRECTORY urdf meshes launch rviz reference tools config worlds
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)
install(FILES README.md 新电脑运行说明.txt
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/gimbal_joint_state.py
  scripts/pitch_linkage_publisher.py
  scripts/gazebo_pitch_controller.py
  scripts/odom_tf_broadcaster.py
  scripts/goal_pose_follower.py
  scripts/sim_attitude_guard.py
  scripts/field_keepout_publisher.py
  scripts/highland_keepout_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
