cmake_minimum_required(VERSION 3.8)
project(sample_library_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch maps config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/check_tray_target.py
  scripts/tray_kinematics.py
  scripts/arm_approach.py
  scripts/sample_pose.py
  scripts/dock_marker_pose.py
  scripts/dock_controller.py
  scripts/dock_mission.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()