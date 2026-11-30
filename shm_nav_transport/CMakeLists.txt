cmake_minimum_required(VERSION 3.16)
project(shm_nav_transport)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(shm_nav_transport_interfaces REQUIRED)
find_package(shm_transport REQUIRED)
add_library(${PROJECT_NAME} SHARED src/message_traits.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC rclcpp::rclcpp
  ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS} ${shm_nav_transport_interfaces_TARGETS}
  shm_transport::shm_transport)
add_library(${PROJECT_NAME}_components SHARED src/relay_components.cpp)
target_link_libraries(${PROJECT_NAME}_components PUBLIC ${PROJECT_NAME} rclcpp_components::component)
target_compile_options(${PROJECT_NAME}_components PRIVATE -Wall -Wextra -Wpedantic)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "shm_nav_transport::ShmOccupancyGridRelayComponent" EXECUTABLE shm_occupancy_grid_relay)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "shm_nav_transport::ShmCostmapRelayComponent" EXECUTABLE shm_costmap_relay)
install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_components EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components nav_msgs nav2_msgs shm_nav_transport_interfaces shm_transport)
ament_package()
