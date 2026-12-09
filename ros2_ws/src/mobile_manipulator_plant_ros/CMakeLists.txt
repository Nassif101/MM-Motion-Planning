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
find_package(trajectory_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(mobile_manipulator_campaign REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(controller_manager REQUIRED)

# Unity's message layouts for the plant's state and scans (spec 5.1).
add_library(plant_ros_conversions STATIC src/conversions.cpp)
target_include_directories(plant_ros_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(plant_ros_conversions PUBLIC mobile_manipulator_plant::plant Eigen3::Eigen
  ${rosgraph_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${trajectory_msgs_TARGETS})
set_target_properties(plant_ros_conversions PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The bridge's pacing, base-command latch and ground-truth record (spec 5.1).
add_library(plant_bridge_parts STATIC src/pacer.cpp src/base_command_latch.cpp src/truth_recorder.cpp)
target_include_directories(plant_bridge_parts PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(plant_bridge_parts PUBLIC mobile_manipulator_plant::plant nlohmann_json::nlohmann_json)
set_target_properties(plant_bridge_parts PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The link between the bridge's plant and the arm's hardware plugin (spec 5.2): its own shared library, linked by the
# bridge and by the plugin, so both see one arm_link() and pluginlib alone loads the plugin library (review T4 M2).
add_library(plant_arm_link SHARED src/arm_link.cpp)
target_include_directories(plant_arm_link PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
# The arm's ros2_control hardware on the plant, loaded by the bridge's controller manager through pluginlib.
add_library(mujoco_arm_system SHARED src/mujoco_arm_system.cpp)
target_link_libraries(mujoco_arm_system PUBLIC plant_arm_link hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp_lifecycle::rclcpp_lifecycle rclcpp::rclcpp)
pluginlib_export_plugin_description_file(hardware_interface mujoco_arm_plugin.xml)

# The bridge node: the plant on one cell, on sim time, with Unity's topics (spec 5.1).
# An executor on its own thread, stopped however the scope ends (the bridge's and the ROS plant's).
add_library(plant_ros_spin STATIC src/spin_thread.cpp)
target_include_directories(plant_ros_spin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(plant_ros_spin PUBLIC rclcpp::rclcpp)
set_target_properties(plant_ros_spin PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(plant_bridge STATIC src/bridge.cpp src/stop_on_signals.cpp)
target_include_directories(plant_bridge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(plant_bridge PUBLIC plant_ros_conversions plant_bridge_parts
  mobile_manipulator_campaign::campaign_cases rclcpp::rclcpp tf2_ros::tf2_ros ament_index_cpp::ament_index_cpp
  ${geometry_msgs_TARGETS} plant_arm_link plant_ros_spin controller_manager::controller_manager)
set_target_properties(plant_bridge PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_executable(plant_bridge_node src/plant_bridge_main.cpp)
set_target_properties(plant_bridge_node PROPERTIES OUTPUT_NAME plant_bridge)
target_link_libraries(plant_bridge_node plant_bridge)


# The session's plant through ROS and the framework's ROS node (spec 5.4).
add_library(ros_plant STATIC src/ros_plant.cpp src/framework_options.cpp)
target_include_directories(ros_plant PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(ros_plant PUBLIC plant_ros_conversions plant_ros_spin mobile_manipulator_campaign::campaign_cases rclcpp::rclcpp
  tf2_ros::tf2_ros nlohmann_json::nlohmann_json ${trajectory_msgs_TARGETS} ${geometry_msgs_TARGETS})
set_target_properties(ros_plant PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_executable(framework_node src/framework_node.cpp)
target_link_libraries(framework_node ros_plant)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions plant_ros_conversions)
  ament_add_gtest(test_bridge_parts test/test_bridge_parts.cpp)
  target_link_libraries(test_bridge_parts plant_bridge_parts)
  find_package(std_msgs REQUIRED)
  ament_add_gtest(test_mujoco_arm_system test/test_mujoco_arm_system.cpp)
  target_link_libraries(test_mujoco_arm_system mujoco_arm_system)
  ament_add_gtest(test_ros_plant test/test_ros_plant.cpp TIMEOUT 120)
  target_link_libraries(test_ros_plant ros_plant plant_bridge)
  ament_add_gtest(test_framework_options test/test_framework_options.cpp)
  target_link_libraries(test_framework_options ros_plant)
  ament_add_gtest(test_bridge_config test/test_bridge_config.cpp)
  target_link_libraries(test_bridge_config plant_bridge)
  ament_add_gtest(test_stop_on_signals test/test_stop_on_signals.cpp)
  target_link_libraries(test_stop_on_signals plant_bridge)
  ament_add_gtest(test_spin_thread test/test_spin_thread.cpp)
  target_link_libraries(test_spin_thread plant_bridge ${std_msgs_TARGETS})
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(TARGETS plant_bridge_node framework_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS plant_ros_conversions plant_bridge_parts plant_ros_spin plant_bridge plant_arm_link mujoco_arm_system ros_plant EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(trajectory_msgs mobile_manipulator_plant mobile_manipulator_campaign rclcpp controller_manager hardware_interface pluginlib rclcpp_lifecycle tf2_ros ament_index_cpp nlohmann_json rosgraph_msgs nav_msgs sensor_msgs geometry_msgs Eigen3)
ament_package()
