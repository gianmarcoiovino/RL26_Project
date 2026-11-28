cmake_minimum_required(VERSION 3.8)
project(officina_manipulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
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

install(TARGETS tool_geometry
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS moveit_test DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
