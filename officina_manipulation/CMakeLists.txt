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

# Libreria: geometria dei tool letta dagli SDF (riusata dall'AttachManager dello Step 5).
add_library(tool_geometry src/tool_geometry.cpp)
target_compile_features(tool_geometry PUBLIC cxx_std_17)
target_include_directories(tool_geometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(tool_geometry moveit_msgs geometry_msgs shape_msgs TinyXML2)
target_link_libraries(tool_geometry Eigen3::Eigen)

# Nodo di prova dello Step 4a.4.
add_executable(moveit_test src/moveit_test.cpp)
target_link_libraries(moveit_test tool_geometry)
ament_target_dependencies(moveit_test rclcpp ament_index_cpp moveit_ros_planning_interface moveit_msgs geometry_msgs)

# Libreria (4a.5): tratto lineare cartesiano + errore del TCP rispetto alla retta + CSV.
add_library(cartesian_move src/cartesian_move.cpp)
target_compile_features(cartesian_move PUBLIC cxx_std_17)
target_include_directories(cartesian_move PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(cartesian_move rclcpp moveit_core moveit_ros_planning_interface)
target_link_libraries(cartesian_move Eigen3::Eigen)

# Collaudo dello Step 4a.5: presa/rilascio tool con tratti cartesiani + attach fisico.
add_executable(tool_change_test src/tool_change_test.cpp)
target_link_libraries(tool_change_test tool_geometry cartesian_move)
ament_target_dependencies(tool_change_test rclcpp ament_index_cpp moveit_ros_planning_interface
  moveit_msgs geometry_msgs std_msgs)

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

install(TARGETS tool_geometry cartesian_move arm_motion
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS moveit_test tool_change_test pick_place_test DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
