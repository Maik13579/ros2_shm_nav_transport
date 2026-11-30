cmake_minimum_required(VERSION 3.16)
project(shm_nav_transport_rviz)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(shm_nav_transport REQUIRED)
find_package(shm_nav_transport_interfaces REQUIRED)
find_package(shm_transport REQUIRED)
add_library(${PROJECT_NAME} SHARED src/shm_displays.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC rclcpp::rclcpp pluginlib::pluginlib
  rviz_common::rviz_common rviz_default_plugins::rviz_default_plugins
  shm_nav_transport::shm_nav_transport shm_transport::shm_transport
  ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS} ${shm_nav_transport_interfaces_TARGETS})
pluginlib_export_plugin_description_file(rviz_common plugins.xml)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md plugins.xml DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib rviz_common rviz_default_plugins
  nav_msgs nav2_msgs shm_nav_transport shm_nav_transport_interfaces shm_transport)
ament_package()
