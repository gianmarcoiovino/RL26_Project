cmake_minimum_required(VERSION 3.8)
project(officina_navigation)

find_package(ament_cmake REQUIRED)

# Le mappe salvate in maps/ dopo la build si installano solo ricompilando il pacchetto.
install(DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME})

# Script Python (Step 4c): ros2 run officina_navigation <nome>.py
install(PROGRAMS scripts/dock_tag_check.py scripts/visual_dock.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
