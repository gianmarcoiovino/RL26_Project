cmake_minimum_required(VERSION 3.8)
project(officina_manipulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(rclcpp_action REQUIRED)        # 5.1b
find_package(officina_interfaces REQUIRED)   # 5.1b






# Libreria (4a.5b): Pilz PTP/LIN + IK deterministica dal seme + errore finale su CSV.
add_library(arm_motion src/arm_motion.cpp)
target_compile_features(arm_motion PUBLIC cxx_std_17)
target_include_directories(arm_motion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(arm_motion rclcpp moveit_core moveit_ros_planning_interface geometry_msgs)
target_link_libraries(arm_motion Eigen3::Eigen)

# Collaudo dello Step 4a.5b: presa diretta della lamiera e pick&place sul banco.
add_executable(pick_place_test src/pick_place_test.cpp)
target_link_libraries(pick_place_test arm_motion)
ament_target_dependencies(pick_place_test rclcpp moveit_ros_planning_interface moveit_msgs
  geometry_msgs shape_msgs std_msgs)
  
# Step 5.1b: server dell'action /pick_place (trasferimento della lamiera fra2mo <-> banco).
add_executable(pick_place_server src/pick_place_server.cpp)
target_link_libraries(pick_place_server arm_motion)
ament_target_dependencies(pick_place_server rclcpp rclcpp_action officina_interfaces
  moveit_ros_planning_interface moveit_msgs geometry_msgs shape_msgs std_msgs)


install(TARGETS arm_motion
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
#install(TARGETS pick_place_test DESTINATION lib/${PROJECT_NAME})
install(TARGETS pick_place_test pick_place_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
