cmake_minimum_required(VERSION 3.8)
project(officina_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp_action REQUIRED)   # 4a.6.3: action FollowJointTrajectory
find_package(control_msgs REQUIRED)   # 4a.6.3: action FollowJointTrajectory

# Libreria: modello di gravita' g(q) con KDL dall'URDF (+ carico agganciato al tip).
add_library(gravity_model src/gravity_model.cpp)
target_compile_features(gravity_model PUBLIC cxx_std_17)
target_include_directories(gravity_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(gravity_model urdf kdl_parser orocos_kdl)
target_link_libraries(gravity_model Eigen3::Eigen)

# Nodo di controllo (4a.6.1: regolazione su un punto; 4a.6.3: action FollowJointTrajectory).
add_executable(pd_gravity_controller src/pd_gravity_controller.cpp)
target_link_libraries(pd_gravity_controller gravity_model)
ament_target_dependencies(pd_gravity_controller rclcpp rclcpp_action control_msgs std_msgs sensor_msgs)

# Strumento: g(q) nelle configurazioni di prova e alfa = max ||dg/dq|| (condizione Kp > alfa).
add_executable(gravity_check src/gravity_check.cpp)
target_link_libraries(gravity_check gravity_model)
ament_target_dependencies(gravity_check rclcpp std_msgs sensor_msgs)

install(TARGETS gravity_model
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS pd_gravity_controller gravity_check DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/pd_step_test.py DESTINATION lib/${PROJECT_NAME})   # 4a.6.2: gradini di taratura
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
