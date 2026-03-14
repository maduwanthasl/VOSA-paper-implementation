cmake_minimum_required(VERSION 3.8)
project(vosa_launch)

find_package(ament_cmake REQUIRED)

# Install launch files, configs, rviz
install(DIRECTORY
  launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
