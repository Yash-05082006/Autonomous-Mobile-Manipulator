cmake_minimum_required(VERSION 3.8)
project(robot_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/station_collision_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
