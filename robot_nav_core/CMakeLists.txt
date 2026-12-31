cmake_minimum_required(VERSION 3.16)
project(robot_nav_core VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)  # downloaded files get the time of extraction
endif()
option(BUILD_TESTING "Build the unit tests" ON)

add_library(robot_nav_core STATIC
  src/distance_field.cpp
  src/episode.cpp
  src/grid.cpp
  src/navigator.cpp
  src/obstacle_avoidance.cpp
  src/occupancy_grid.cpp
  src/path_follower.cpp
  src/planner.cpp
  src/room.cpp
  src/simulator.cpp
  src/slam.cpp)
target_compile_features(robot_nav_core PUBLIC cxx_std_17)
target_compile_options(robot_nav_core PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(robot_nav_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(robot_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

foreach(app demo benchmark)
  add_executable(${app} apps/${app}.cpp)
  target_link_libraries(${app} PRIVATE robot_nav_core)
endforeach()

if(BUILD_TESTING)
  enable_testing()
  # Use an installed GoogleTest if there is one, otherwise download it.
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
      URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926)
    FetchContent_MakeAvailable(googletest)
  endif()
  include(GoogleTest)
  add_executable(core_tests
    test/test_episode.cpp
    test/test_geometry.cpp
    test/test_mapping.cpp
    test/test_motion.cpp
    test/test_planner.cpp
    test/test_simulator.cpp
    test/test_slam.cpp)
  target_link_libraries(core_tests PRIVATE robot_nav_core GTest::gtest_main)
  gtest_discover_tests(core_tests)
endif()

# Installation, so that the ROS 2 package can find this library.
install(TARGETS robot_nav_core EXPORT robot_nav_coreTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT robot_nav_coreTargets
  FILE robot_nav_coreConfig.cmake
  NAMESPACE robot_nav_core::
  DESTINATION share/robot_nav_core/cmake)
install(FILES package.xml DESTINATION share/robot_nav_core)
