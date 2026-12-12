cmake_minimum_required(VERSION 3.8)
project(officina_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Action del progetto (Step 5): Dock (fra2mo, Python), PickPlace (iiwa, C++).
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Dock.action"
  "action/PickPlace.action"
  "action/LocateWorkpiece.action"   # 5b
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
