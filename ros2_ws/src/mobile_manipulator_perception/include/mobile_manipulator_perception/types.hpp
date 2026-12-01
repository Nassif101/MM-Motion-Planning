#pragma once
// The perception pipeline's plain types (design docs/superpowers/specs/2026-11-28-perception-design.md; plan
// docs/superpowers/plans/2026-12-01-perception.md). Everything is in the map frame and in simulation time.
#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_routing/observation.hpp"

namespace mobile_manipulator_perception
{
// Initial values (plan Task 2), each checked on the slices' ensembles and recorded with its reason in
// docs/experiments/perception/results.md.
struct PerceptionConfig
{
  double voxel_m = 0.05;
  double z_min_m = 0.05, z_max_m = 2.2;  // the height band integrated: above the ground's noise, to the panel's top + 0.3 m
  double range_m = 6.0;                  // from the sensor: F2's view (8 s at 0.8 of v_max) plus braking and room
  double self_tolerance_m = 0.03;        // the robot's and the panel's primitives grown by this
  double map_tolerance_m = 0.06;         // 3 sigma of the lidar's 0.02 m range noise
  double confirm_s = 2.0, gap_s = 1.0, decay_s = 10.0;  // spec 2 plan Task 11's persistence
  double latency_s = 0.1;                // the simulated delay from a scan's end to its exports
  double route_period_s = 0.5;           // the route layer at 2 Hz
  int max_boxes = 64;
};

// A scan's returns in the map frame, index-aligned: the point, the sensor's position when it was measured, its
// batch's time and its batch's index in the observation it came from. Filters remove points and keep the alignment.
struct ScanPoints
{
  std::vector<Eigen::Vector3d> points, origins;
  std::vector<double> t;
  std::vector<std::uint32_t> batch;
  std::size_t size() const { return points.size(); }
};

// Every point of the observation with its batch's sensor pose (mobile_manipulator_routing::to_map).
ScanPoints to_map_points(const mobile_manipulator_routing::LidarObservation & observation);

// Removes the points flagged in `remove` (one flag per point) and returns how many; the alignment is kept.
std::size_t erase_points(ScanPoints & points, const std::vector<bool> & remove);
}  // namespace mobile_manipulator_perception
