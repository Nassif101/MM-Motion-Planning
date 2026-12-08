cmake_minimum_required(VERSION 3.22)
project(mobile_manipulator_campaign CXX)

# The glue between the ROS-free MuJoCo plant and the framework (MuJoCo plant spec Section 2.1).
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
# The plant's speed is part of what it is for: never build it unoptimized by accident (the workspace's cb passes
# RelWithDebInfo; a bare colcon build passes none).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(mobile_manipulator_plant REQUIRED)
find_package(mobile_manipulator_mpc REQUIRED)
find_package(mobile_manipulator_medium REQUIRED)
find_package(mobile_manipulator_geometry REQUIRED)
find_package(mobile_manipulator_navigation REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenSSL REQUIRED)  # SHA-256 of the profile and models in the run log's Hello
find_package(yaml-cpp REQUIRED)
# Spec 2: the portable lattice planner (a plain CMake package; no ROS graph)
find_package(mobile_manipulator_routing REQUIRED)
find_package(mobile_manipulator_perception REQUIRED)

# The glue: adapters, the MuJoCo plant behind the closed loop's interface, the node's arm command path, scenarios. No ROS
# graph; it links B5's arm_stream (its stream points are B5's own code, beside the JTC sampler's message types).
add_library(campaign STATIC src/adapters.cpp src/scenario_setup.cpp src/mujoco_plant.cpp src/arm_command_path.cpp src/replay.cpp
            src/perception_feed.cpp)
target_include_directories(campaign PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(campaign PUBLIC mobile_manipulator_plant::plant mobile_manipulator_mpc::mpc mobile_manipulator_mpc::arm_stream
                      mobile_manipulator_perception::perception mobile_manipulator_routing::routing)
set_target_properties(campaign PROPERTIES POSITION_INDEPENDENT_CODE ON)
# Cells from recorded runs (rosbag2): the only part that reads ROS bags.
# Spec 2 Tasks 6-7: the goal manager (portable: test/portable builds it without ROS) and the routing adapter (V2 map,
# projected base footprint, pinned primitives) for the session's generated routes.
add_library(campaign_cases STATIC src/closed_loop_case.cpp src/session.cpp src/stream_server.cpp src/demo_server.cpp
            src/lidar_fixture.cpp src/goal_manager.cpp src/routing_inputs.cpp src/goal_script.cpp src/goal_records.cpp
            src/observation_adapter.cpp src/perception_metrics.cpp src/worker_policy.cpp)
target_link_libraries(campaign_cases PUBLIC campaign mobile_manipulator_medium::bench_setup mobile_manipulator_mpc::replay_bag
                      mobile_manipulator_routing::routing mobile_manipulator_geometry::geometry
                      ament_index_cpp::ament_index_cpp yaml-cpp OpenSSL::Crypto)
set_target_properties(campaign_cases PROPERTIES POSITION_INDEPENDENT_CODE ON)
# the routing package is plain CMake (not in the ament index): its config gives the installed primitive data
target_compile_definitions(campaign_cases PRIVATE ROUTING_DATA_DIR="${mobile_manipulator_routing_DATA_DIR}")
add_executable(plant_replay src/plant_replay.cpp)
target_link_libraries(plant_replay campaign ament_index_cpp::ament_index_cpp)
add_executable(plant_campaign src/plant_campaign.cpp)
target_link_libraries(plant_campaign campaign_cases campaign ament_index_cpp::ament_index_cpp)
add_executable(plant_demo_server src/plant_demo_server.cpp)
target_link_libraries(plant_demo_server campaign_cases campaign ament_index_cpp::ament_index_cpp)
add_executable(plant_lidar_fixture src/plant_lidar_fixture.cpp)
target_link_libraries(plant_lidar_fixture campaign_cases campaign ament_index_cpp::ament_index_cpp)
# Plans recorded route requests without a closed loop (passage approach slice 1).
add_executable(route_requests src/route_requests.cpp)
target_link_libraries(route_requests campaign_cases campaign ament_index_cpp::ament_index_cpp)
install(TARGETS plant_replay plant_campaign plant_demo_server plant_lidar_fixture route_requests DESTINATION lib/${PROJECT_NAME})
install(TARGETS campaign campaign_cases EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_profile_consistency test/test_profile_consistency.cpp)
  target_link_libraries(test_profile_consistency mobile_manipulator_plant::plant mobile_manipulator_medium::medium
                        ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_distance_agreement test/test_distance_agreement.cpp TIMEOUT 600)
  target_link_libraries(test_distance_agreement mobile_manipulator_plant::plant mobile_manipulator_mpc::mpc
                        ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_arm_command_path test/test_arm_command_path.cpp)
  target_link_libraries(test_arm_command_path campaign_cases ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_replay test/test_replay.cpp TIMEOUT 300)
  target_link_libraries(test_replay campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_scenario_setup test/test_scenario_setup.cpp)
  target_link_libraries(test_scenario_setup campaign ament_index_cpp::ament_index_cpp)
  # E1 runs the corpus cells closed loop twice each (minutes)
  get_filename_component(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE)
  ament_add_gtest(test_session test/test_session.cpp TIMEOUT 900)
  target_link_libraries(test_session campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_lidar_fixture test/test_lidar_fixture.cpp TIMEOUT 600)
  target_link_libraries(test_lidar_fixture campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_demo_server test/test_demo_server.cpp TIMEOUT 600)
  target_link_libraries(test_demo_server campaign_cases campaign ament_index_cpp::ament_index_cpp)
  target_compile_definitions(test_demo_server PRIVATE REPO_ROOT="${REPO_ROOT}")
  ament_add_gtest(test_equivalence test/test_equivalence.cpp TIMEOUT 3600)
  target_link_libraries(test_equivalence campaign_cases)
  target_compile_definitions(test_equivalence PRIVATE REPO_ROOT="${REPO_ROOT}"
    CORPUS="docs/experiments/mujoco-plant/corpus_campaign_a.json")
  set_tests_properties(test_equivalence PROPERTIES RUN_SERIAL TRUE)
  ament_add_gtest(test_goal_manager test/test_goal_manager.cpp)
  target_link_libraries(test_goal_manager campaign_cases)
  ament_add_gtest(test_routing_inputs test/test_routing_inputs.cpp)
  target_link_libraries(test_routing_inputs campaign_cases)
  get_filename_component(PACKAGES_SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/.. ABSOLUTE)
  target_compile_definitions(test_routing_inputs PRIVATE PACKAGES_SOURCE="${PACKAGES_SOURCE}")
  ament_add_gtest(test_generated_session test/test_generated_session.cpp TIMEOUT 900)
  target_link_libraries(test_generated_session campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_perception_condition test/test_perception_condition.cpp TIMEOUT 900)
  target_link_libraries(test_perception_condition campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_perception_session test/test_perception_session.cpp TIMEOUT 900)
  target_link_libraries(test_perception_session campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_perception_metrics test/test_perception_metrics.cpp)
  target_link_libraries(test_perception_metrics campaign_cases)
  ament_add_gtest(test_stop_check_qualification test/test_stop_check_qualification.cpp TIMEOUT 1800)
  target_link_libraries(test_stop_check_qualification campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_self_contacts test/test_self_contacts.cpp TIMEOUT 600)
  target_link_libraries(test_self_contacts campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_stop_check_session test/test_stop_check_session.cpp TIMEOUT 1200)
  target_link_libraries(test_stop_check_session campaign_cases campaign)
  ament_add_gtest(test_run_evidence test/test_run_evidence.cpp TIMEOUT 600)
  target_link_libraries(test_run_evidence campaign_cases campaign)
  target_compile_definitions(test_run_evidence PRIVATE PLANT_CAMPAIGN_BIN="$<TARGET_FILE:plant_campaign>")
  add_dependencies(test_run_evidence plant_campaign)
  ament_add_gtest(test_worker_policy test/test_worker_policy.cpp)
  target_link_libraries(test_worker_policy campaign_cases)
  ament_add_gtest(test_perception_feed test/test_perception_feed.cpp)
  target_link_libraries(test_perception_feed campaign)
  ament_add_gtest(test_perception_frames test/test_perception_frames.cpp TIMEOUT 900)
  target_link_libraries(test_perception_frames campaign_cases campaign mobile_manipulator_perception::perception
    ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_observations test/test_observations.cpp TIMEOUT 900)
  target_link_libraries(test_observations campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_goal_script test/test_goal_script.cpp TIMEOUT 900)
  target_link_libraries(test_goal_script campaign_cases campaign ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_v2_routes test/test_v2_routes.cpp TIMEOUT 900)
  target_link_libraries(test_v2_routes campaign_cases yaml-cpp)
  target_compile_definitions(test_v2_routes PRIVATE PACKAGES_SOURCE="${PACKAGES_SOURCE}")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mobile_manipulator_plant mobile_manipulator_medium mobile_manipulator_mpc mobile_manipulator_routing
                          mobile_manipulator_geometry mobile_manipulator_perception yaml-cpp OpenSSL)
ament_package()
