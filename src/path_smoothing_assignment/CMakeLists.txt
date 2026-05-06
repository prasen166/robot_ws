cmake_minimum_required(VERSION 3.8)
project(path_smoothing_assignment)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/waypoint_publisher_node
  scripts/trajectory_controller_node
  scripts/obstacle_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
