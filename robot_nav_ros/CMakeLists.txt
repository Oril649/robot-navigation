cmake_minimum_required(VERSION 3.16)
project(robot_nav_ros)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_nav_core REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

foreach(node simulator slam planner controller)
  add_executable(${node}_node src/${node}_node.cpp)
  target_include_directories(${node}_node PRIVATE include)
  target_link_libraries(${node}_node robot_nav_core::robot_nav_core)
  ament_target_dependencies(${node}_node
    geometry_msgs message_filters nav_msgs rclcpp sensor_msgs std_msgs tf2_ros)
  install(TARGETS ${node}_node DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_include_directories(test_conversions PRIVATE include)
  target_link_libraries(test_conversions robot_nav_core::robot_nav_core)
  ament_target_dependencies(test_conversions geometry_msgs nav_msgs sensor_msgs)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_navigation.launch.py TIMEOUT 300)
endif()

ament_package()
