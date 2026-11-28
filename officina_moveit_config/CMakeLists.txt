cmake_minimum_required(VERSION 3.8)
project(officina_moveit_config)

find_package(ament_cmake REQUIRED)

#cambiato in 4a.4
#install(DIRECTORY config srdf launch
#  DESTINATION share/${PROJECT_NAME})
  
install(DIRECTORY config srdf launch rviz
  DESTINATION share/${PROJECT_NAME})
  
ament_package()
