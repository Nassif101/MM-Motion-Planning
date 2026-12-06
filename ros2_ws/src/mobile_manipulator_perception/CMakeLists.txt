cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator_perception)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(mobile_manipulator_geometry REQUIRED)
find_package(mobile_manipulator_navigation REQUIRED)
find_package(mobile_manipulator_routing REQUIRED)

# Lidar perception in the known world (design docs/superpowers/specs/2026-11-28-perception-design.md): it consumes the
# routing core's LidarObservation (no ground-truth labels by construction: this package links neither the plant nor
# MuJoCo), the robot's collision primitives and the known boxes; no ROS graph.
add_library(perception STATIC src/scan_points.cpp src/self_filter.cpp src/map_subtraction.cpp src/voxel_layer.cpp
  src/box_export.cpp src/route_layer.cpp src/tracker.cpp src/perception.cpp)
target_compile_features(perception PUBLIC cxx_std_17)
target_compile_options(perception PRIVATE -Wall -Wextra -Wpedantic -O2)
set_target_properties(perception PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(perception PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(perception PUBLIC Eigen3::Eigen mobile_manipulator_geometry::geometry
  mobile_manipulator_navigation::scenario_tools mobile_manipulator_routing::routing)

install(TARGETS perception EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 mobile_manipulator_geometry mobile_manipulator_navigation mobile_manipulator_routing)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  foreach(name self_filter map_subtraction voxel_layer box_export route_layer tracker perception)
    ament_add_gtest(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} perception ament_index_cpp::ament_index_cpp)
  endforeach()
endif()

ament_package()
