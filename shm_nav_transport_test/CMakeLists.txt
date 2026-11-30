cmake_minimum_required(VERSION 3.16)
project(shm_nav_transport_test)
find_package(ament_cmake REQUIRED)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(nav2_shm_costmap REQUIRED)
  find_package(shm_nav_transport_rviz REQUIRED)
  find_package(shm_nav_transport REQUIRED)
  add_executable(shm_nav_test_peer src/interop_peer.cpp)
  target_link_libraries(shm_nav_test_peer shm_nav_transport::shm_nav_transport)
  target_compile_options(shm_nav_test_peer PRIVATE -Wall -Wextra -Wpedantic)
  ament_add_pytest_test(test_interop test/test_interop.py TIMEOUT 90
    ENV "SHM_NAV_TEST_PEER=$<TARGET_FILE:shm_nav_test_peer>"
      "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
      "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" "ROS_DOMAIN_ID=225")
  ament_add_gtest(test_nav_layers test/test_nav_layers.cpp TIMEOUT 90)
  target_link_libraries(test_nav_layers nav2_shm_costmap::nav2_shm_costmap)
  set_tests_properties(test_nav_layers PROPERTIES ENVIRONMENT
    "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs;RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=226")
  ament_add_gtest(test_relays test/test_relays.cpp TIMEOUT 60)
  target_link_libraries(test_relays shm_nav_transport::shm_nav_transport_components)
  set_tests_properties(test_relays PROPERTIES ENVIRONMENT
    "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs;RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=227")
  ament_add_gtest(test_rviz_plugins test/test_rviz_plugins.cpp TIMEOUT 30)
  target_link_libraries(test_rviz_plugins shm_nav_transport_rviz::shm_nav_transport_rviz)
endif()
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
