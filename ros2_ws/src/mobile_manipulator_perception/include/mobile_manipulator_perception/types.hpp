#pragma once
// The perception pipeline's plain types (design docs/superpowers/specs/2026-11-28-perception-design.md; plan
// docs/superpowers/plans/2026-12-01-perception.md). Everything is in the map frame and in simulation time.
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_routing/grid.hpp"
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
  // A voxel is confirmed when this many scans hit it within its streak (and the streak spans confirm_s): the range
  // noise is an unbounded Gaussian, so a rare return more than map_tolerance_m off a known wall recurs in a voxel.
  int confirm_hits = 5;
  double latency_s = 0.1;                // the simulated delay from a scan's end to its exports
  double route_period_s = 0.5;           // the route layer at 2 Hz
  int max_boxes = 64;
  // An occupied voxel is cleared after this many scans in which a ray passed through it and none ended in it: one
  // grazing scan (2 cm range noise at a voxel's edge) does not clear a surface.
  int clear_scans = 3;
  // A ray clears up to this far short of its end: the surface it ended on scatters over 5 sigma of the range noise,
  // and at range a surface voxel gets less than one return a scan, so a ray ending just behind it is not evidence
  // that it is free.
  double clear_margin_m = 0.10;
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

// An axis-aligned box in the map frame.
struct Aabb
{
  Eigen::Vector3d lo, hi;
};

// A perceived static obstacle as the planners get it: a box of confirmed voxels, named "perceived/<id>". The name
// stays with the box while its voxels persist (B5 keeps state per obstacle pair).
struct PerceivedBox
{
  std::string name;
  Aabb box;
};

// A tracked moving object (plan Task 8), named "track/<id>": its box's centre, full size and velocity at `stamp`.
struct Track
{
  std::string name;
  Eigen::Vector3d center = Eigen::Vector3d::Zero(), size = Eigen::Vector3d::Zero(), velocity = Eigen::Vector3d::Zero();
  double stamp = 0.0;
  bool coasting = false;  // no detection in the last scan
};

// What one observation produced. `route` is set at most every route_period_s, when the confirmed voxels changed.
struct PerceptionUpdate
{
  double t_scan_end = 0.0;
  std::vector<PerceivedBox> boxes;
  std::vector<Track> tracks;  // empty until plan Task 8
  std::optional<std::vector<mobile_manipulator_routing::Cell>> route;
  std::size_t self_removed = 0, known_removed = 0, unexplained = 0;
  double compute_s = 0.0;  // update()'s wall time, for the timing gate only: it never feeds a result
};

// Removes the points flagged in `remove` (one flag per point) and returns how many; the alignment is kept.
std::size_t erase_points(ScanPoints & points, const std::vector<bool> & remove);
}  // namespace mobile_manipulator_perception
