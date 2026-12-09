cmake_minimum_required(VERSION 3.8)
project(rover)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# Install `modes` into both PATH (`bin/`) and `ros2 run rover modes` (`lib/rover/`)
install(
  PROGRAMS scripts/modes
  DESTINATION bin
)
install(
  PROGRAMS scripts/modes
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
