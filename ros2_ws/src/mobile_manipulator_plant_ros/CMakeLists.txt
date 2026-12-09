cmake_minimum_required(VERSION 3.22)
project(mobile_manipulator_plant_ros CXX)

# The MuJoCo plant through ROS 2 (spec 3, docs/superpowers/specs/2026-12-09-mujoco-ros2-bridge-design.md).
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(mobile_manipulator_plant REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Unity's message layouts for the plant's state and scans (spec 5.1).
add_library(plant_ros_conversions STATIC src/conversions.cpp)
target_include_directories(plant_ros_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(plant_ros_conversions PUBLIC mobile_manipulator_plant::plant Eigen3::Eigen
  ${rosgraph_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS})
set_target_properties(plant_ros_conversions PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions plant_ros_conversions)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS plant_ros_conversions EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mobile_manipulator_plant rosgraph_msgs nav_msgs sensor_msgs geometry_msgs Eigen3)
ament_package()
