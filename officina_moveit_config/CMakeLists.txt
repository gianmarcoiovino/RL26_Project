cmake_minimum_required(VERSION 3.8)
project(officina_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config srdf launch
  DESTINATION share/${PROJECT_NAME})
  
install(DIRECTORY config srdf launch rviz)

ament_package()
