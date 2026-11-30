cmake_minimum_required(VERSION 3.16)
project(shm_nav_transport_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(shm_transport_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ShmOccupancyGrid.msg" "msg/ShmCostmap.msg"
  DEPENDENCIES std_msgs nav_msgs nav2_msgs shm_transport_interfaces)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
