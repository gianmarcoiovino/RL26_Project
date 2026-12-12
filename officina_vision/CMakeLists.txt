cmake_minimum_required(VERSION 3.8)
project(officina_vision)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

# Script Python (Step 5b): ros2 run officina_vision workpiece_locator.py
install(PROGRAMS scripts/workpiece_locator.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
