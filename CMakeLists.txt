cmake_minimum_required(VERSION 3.10)
project(line_maze_solver)

find_package(ament_cmake REQUIRED)

install(DIRECTORY city_scenery config ground_plane launch model urdf worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  src/nodes/cnn_follower.py
  src/nodes/pid_follower.py
  src/nodes/telemetry_publisher.py
  src/nodes/telemetry_core.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
