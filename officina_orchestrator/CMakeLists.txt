cmake_minimum_required(VERSION 3.8)
project(officina_orchestrator)

find_package(ament_cmake REQUIRED)

# 5.2: solo config/. Dal 5.3 anche launch/ (full_mission.launch.py). install(DIRECTORY config 
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

# Script Python: ros2 run officina_orchestrator orchestrator.py
install(PROGRAMS scripts/orchestrator.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
