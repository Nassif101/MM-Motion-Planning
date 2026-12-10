#pragma once
// Perception plan Task 5: the validation side of the perceived condition. It may read what the perception must not:
// the plant's ground truth (where the unknown obstacles really are) and the scans' labels (which geom a return came
// from). It judges the perception's output and feeds nothing back: a perceived box that lies on no unknown obstacle
// is a phantom; an obstacle's detection delay runs from its first lidar return to the first box on it that reached
// the planners. Task 9, the workers: the tracks the planners have against the movers' true positions (errors, ghost
// tracks, the detection delay), the boxes the workers leave behind (ghost boxes) and the refusals they cause (ghost
// holds), and the time a worker near the robot goes untracked.
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "mobile_manipulator_campaign/observation_adapter.hpp"
#include "mobile_manipulator_navigation/known_world.hpp"
#include "mobile_manipulator_perception/types.hpp"

namespace mobile_manipulator_campaign
{
// Something in the plant that the planners were not told about (an obstacle flagged unknown, or a known box the map
// error moved): its true axis-aligned extent and its geom in the plant's model (-1: unknown to the labels).
struct TrueObstacle
{
  std::string name;
  Eigen::Vector3d lo, hi;
  int geom = -1;
};

// The truth about `box` (as the scenario has it) standing with its centre at `center` (where the plant has it: a map
// error moves the plant's copy). An upright box: its yawed footprint's bounds; a tilted one (campaign revision): its
// axis-aligned extent |R| size / 2 about the centre.
TrueObstacle true_obstacle(const mobile_manipulator_navigation::Box & box, const Eigen::Vector3d & center, int geom);

// A scenario mover (Task 9): its name, full size and geom in the plant's model (-1: unknown to the labels).
struct TrueMover
{
  std::string name;
  Eigen::Vector3d size;
  int geom = -1;
};

// Perception plan Task 10: the segment from `sensor` to `point` passes through the panel box (`panel_pose`: its centre and
// orientation in the map frame; `panel_size`: its full extent) and leaves it before the point: the point lies in the
// panel's shadow. A point on the panel itself, or short of it, is not. A sensor inside the box (not reachable: the lidar
// is below the carried panel) shadows every point beyond the box (the Task 10 review's M11).
bool in_panel_shadow(const Eigen::Vector3d & sensor, const Eigen::Isometry3d & panel_pose, const Eigen::Vector3d & panel_size,
                     const Eigen::Vector3d & point);

class PerceptionAudit
{
public:
  static constexpr double kMatchM = 1.0;  // a track within this of a mover's true centre is that mover's (plan Task 9)
  static constexpr double kNearM = 1.5;   // a mover this close to the robot's base should be tracked (the near field)
  // `tolerance_m`: a perceived box within this distance of a true obstacle's extent is that obstacle's (a voxel, the
  // range noise and the margin the layer keeps: 0.15 m).
  explicit PerceptionAudit(std::vector<TrueObstacle> unknown, double tolerance_m = 0.15, std::vector<TrueMover> movers = {});
  // A drained scan's labels at its end time: the first return of each unknown obstacle.
  void on_scan(double t_scan_end, const ScanLabels & labels);
  // The boxes the planners have at time t (every cycle, or whenever they change). Task 9: of the boxes on no unknown
  // obstacle, one on a mover where it is now is that mover perceived, one on a mover's swept path but not where it is
  // now a ghost box (what a worker left behind), the others phantoms.
  void on_applied(double t, const std::vector<mobile_manipulator_perception::PerceivedBox> & boxes);
  // Task 9, every control cycle: the movers' true positions, the tracks the planners have (predicted to t from their
  // stamps, as B5 does) and the robot's base position.
  void on_world(double t, const std::vector<std::pair<std::string, Eigen::Vector2d>> & movers,
                const std::vector<mobile_manipulator_perception::Track> & tracks, const Eigen::Vector2d & robot);
  // Task 9: a refused command whose closest obstacle is `obstacle`: a ghost hold when that is a ghost box now.
  void on_hold(const std::string & obstacle);
  // Task 10 (Amendment 1), every drained scan: the sensor's position, the panel's true pose and size, the movers' true
  // positions. Per mover and unknown obstacle whose centre lies within range_m of the sensor: a scan in range, one with
  // any of its 8 corners in the panel's shadow, one with every corner and its centre in it.
  void on_occlusion(const Eigen::Vector3d & sensor, const Eigen::Isometry3d & panel_pose, const Eigen::Vector3d & panel_size,
                    const std::vector<std::pair<std::string, Eigen::Vector2d>> & movers, double range_m);
  // phantom_boxes: distinct perceived boxes (by name) that lay on no unknown obstacle at some time; phantom_names (at
  // most 16); per unknown obstacle first_return_s, first_box_s and detection_delay_s (null until seen or exported).
  // Task 4-5 review I2, how much more than the obstacles the boxes on them claim: overreach_max_m, the largest
  // distance of a box corner from the nearest unknown obstacle's true extent over the run (a box exact to the voxel
  // reaches a voxel and the noise; a coarsened one far more); excess_m3_max, the largest volume of the applied boxes
  // outside the unknown obstacles grown by the tolerance, at any update; excess_share_max, that volume over the
  // boxes' whole volume at the same update. Task 9 (with movers): per mover first_return_s, moved_s (when it set off),
  // first_track_s and detection_delay_s (from its first lidar return after it set off to the first track on it the
  // planners had after it set off, the Task 9 review's M3); ghost_box_longest_s (the longest a ghost box stayed one: a
  // box on a mover's path, not on the mover now, overlapping a place where a box was on the mover at an earlier update,
  // the review's M2; places, not names, since the export renames boxes; a box on the path elsewhere is a phantom);
  // track_position_error_m
  // and track_velocity_error_mps (mean, p95, samples: every cycle, every track matched within kMatchM of a mover's true
  // centre, at the time, with the velocity B5 uses); ghost_tracks (distinct tracks that matched no mover at some
  // cycle) and their names (at most 16); ghost_boxes and names; ghost_holds; untracked_near_s (the time a mover within
  // kNearM of the robot's base had no track after it set off: a waiting worker is static evidence by design, M3).
  // Task 10: occlusion (per mover and unknown obstacle: scans in range, any_corner, all_corners), occluded_scans_any and
  // occluded_scans_all (their sums: object-scans, one per object in range per scan, the review's M13). Every corner
  // in the shadow cannot happen to an object standing on the floor while the panel is above the sensor: its bottom
  // corners lie below the sensor (the review's M10).
  nlohmann::json summary() const;

private:
  struct Seen
  {
    std::optional<double> first_return, first_box;
  };
  std::vector<TrueObstacle> unknown_;
  double tolerance_;
  std::vector<Seen> seen_;
  std::set<std::string> phantoms_;
  double overreach_max_ = 0.0, excess_m3_max_ = 0.0, excess_share_max_ = 0.0;
  // Task 9
  struct Walk
  {
    std::optional<double> first_return, first_track, moved;  // moved: when it set off (5 cm from where it stood first)
    Eigen::Vector2d start = Eigen::Vector2d::Zero();
    std::deque<std::pair<double, Eigen::Vector2d>> recent;  // the last 0.2 s of positions (its velocity)
    std::vector<Eigen::Vector2d> path;                      // where it has been, every 5 cm
    Eigen::Vector2d now = Eigen::Vector2d::Zero();
    bool placed = false;
  };
  std::vector<TrueMover> movers_;
  std::vector<Walk> walks_;
  std::vector<double> position_errors_, velocity_errors_;
  std::set<std::string> ghost_tracks_, ghost_boxes_, ghosts_now_;
  std::map<std::string, std::pair<double, double>> ghost_seen_;  // each ghost box's first and last time as a ghost
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> held_;  // where boxes were on a mover (x-y extents)
  struct Shadowed
  {
    long scans = 0, any_corner = 0, all_corners = 0;
  };
  std::map<std::string, Shadowed> shadowed_;  // Task 10, by mover or unknown obstacle
  long ghost_holds_ = 0;
  double untracked_near_s_ = 0.0, last_world_t_ = 0.0;
  bool any_world_ = false;
};
}  // namespace mobile_manipulator_campaign
