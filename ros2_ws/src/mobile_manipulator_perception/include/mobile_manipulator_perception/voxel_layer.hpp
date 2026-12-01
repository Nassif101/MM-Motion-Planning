#pragma once
// The persistent observed layer (plan Task 3; spec 2 plan Task 11's persistence in 3D): voxels of the map frame that
// the lidar's unexplained returns keep hitting become occupied; an occupied voxel returns to free when rays pass
// through it without ending in it, and is forgotten when it has not been hit for decay_s. Rays clear only what they
// pass through: a voxel that is shadowed, out of range or met by no return is never cleared and never reported free.
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mobile_manipulator_perception/types.hpp"

namespace mobile_manipulator_perception
{
// Unobserved: no evidence (the default, and an occupied voxel forgotten after decay_s); Free: an occupied or candidate
// voxel that rays passed through; Candidate: hit, not yet confirmed; Occupied: confirmed.
enum class VoxelState : std::uint8_t { Unobserved, Free, Candidate, Occupied };

class VoxelLayer
{
public:
  explicit VoxelLayer(const PerceptionConfig & config);
  // One scan at time t. `occupied`: the unexplained returns (their end voxels are hit); `clearing`: every return whose
  // ray is known to have crossed free space up to its end (the scan's points after the self-filter). Only points
  // within [z_min_m, z_max_m] and range_m of their origin are hit; rays clear up to range_m and stop clear_margin_m
  // short of their end. std::invalid_argument when t is earlier than the last scan's.
  void integrate(const ScanPoints & clearing, const ScanPoints & occupied, double t);
  VoxelState state(const Eigen::Vector3i & voxel) const;
  Eigen::Vector3i voxel_of(const Eigen::Vector3d & point) const;
  // The confirmed voxels, sorted by (x, y, z).
  std::vector<Eigen::Vector3i> occupied() const;
  // Increments whenever the set of confirmed voxels changes.
  std::uint64_t revision() const { return revision_; }
  double voxel_m() const { return config_.voxel_m; }
  void clear();

private:
  struct Cell
  {
    VoxelState state = VoxelState::Unobserved;
    double first_hit = 0.0, last_hit = 0.0;  // the confirming streak's start; the last scan that hit it
    double last_miss = -1.0;                 // the last scan in which a ray passed through it
    int misses = 0;                          // such scans since the last hit
    int hits = 0;                            // scans that hit it within the confirming streak
  };
  static std::uint64_t key(const Eigen::Vector3i & v);
  static Eigen::Vector3i unkey(std::uint64_t k);
  void pass(const Eigen::Vector3i & voxel, double t, bool & changed);
  PerceptionConfig config_;
  std::unordered_map<std::uint64_t, Cell> cells_;  // candidate, occupied and cleared voxels only
  std::unordered_set<std::uint64_t> blocks_;       // coarse blocks holding a candidate or occupied voxel
  double last_t_ = 0.0;
  bool any_ = false;
  std::uint64_t revision_ = 0;
};
}  // namespace mobile_manipulator_perception
