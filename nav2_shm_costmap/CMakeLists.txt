cmake_minimum_required(VERSION 3.16)
project(nav2_shm_costmap)
find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(shm_nav_transport REQUIRED)
find_package(shm_nav_transport_interfaces REQUIRED)
find_package(shm_transport REQUIRED)
add_library(${PROJECT_NAME} SHARED src/shm_layers.cpp src/shm_publishers.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC nav2_costmap_2d::layers
  nav2_costmap_2d::nav2_costmap_2d_core pluginlib::pluginlib rclcpp::rclcpp
  shm_nav_transport::shm_nav_transport shm_transport::shm_transport
  ${shm_nav_transport_interfaces_TARGETS} ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS})
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins.xml)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md plugins.xml DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(nav2_costmap_2d pluginlib rclcpp nav_msgs nav2_msgs
  shm_nav_transport shm_nav_transport_interfaces shm_transport)
ament_package()
