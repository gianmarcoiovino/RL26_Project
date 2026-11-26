cmake_minimum_required(VERSION 3.8)
project(officina_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models launch
  DESTINATION share/${PROJECT_NAME})

# Aggiunge share/officina_gazebo/models a IGN_GAZEBO_RESOURCE_PATH dopo il source
# (serve anche per lanciare 'ign gazebo officina.sdf' a mano).
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
