#pragma once
// Phase 5C (workers in the robot's way; docs/superpowers/specs/2026-12-07-phase5c-workers-design.md): who is a worker,
// as the planners see it, and the worker policy's values. A worker is a scenario mover or a perceived track (the
// world's Mover and Track kinds) or a person-sized object perception found standing (design G7); a box a demo user
// placed and F2's own reserved boxes (the Box kind) never are.
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_mpc/world.hpp"

namespace mobile_manipulator_medium
{
// medium.yaml's `workers:` block (every key optional with these defaults; an unknown key throws).
struct WorkerConfig
{
  bool policy = false;            // the switch (plant_campaign --worker-policy); false: no worker is treated specially
  double clearance_m = 0.4;       // the person clearance the planners keep (not below margins.arm)
  double still_s = 2.0;           // a worker slower than still_speed_mps this long is standing
  double wait_s = 10.0;           // blocked this long: a longer way round is taken, or "blocked" reported
  double detour_ratio = 0.25;     // a route longer than the blocked remainder by more than this share ...
  double detour_m = 5.0;          // ... or this length is "another way" (taken only after wait_s)
  double reserve_ahead_s = 3.0;   // a walking worker's path kept clear this far ahead (it walks on) ...
  double reserve_back_s = 1.0;    // ... and this far back (it turns back); where it is: it stops
  double still_speed_mps = 0.15;  // below this a worker counts as not walking
  double walk_speed_mps = 0.3;    // a standing worker walks again: above this for walk_s ...
  double walk_s = 0.5;
  double walk_m = 0.3;            // ... or this far from where it stood
  double band_half_m = 0.385;     // "in the way": its box grown by clearance_m meets the route ahead's band of this
                                  // half-width (vertical carry) ...
  double reach_m = 6.0;           // ... within this distance along the route
  double slow_pass_scale = 0.5;   // the speed share at most this where the route band comes within ...
  double slow_pass_m = 1.0;       // ... this distance of a standing worker's box
  // the back-off amendment (2026-12-09): after wait_s inside a standing worker's block of the route map, straight back
  // until the route search can start again, at most this far; 0: no back-off (Phase 5C as merged)
  double backoff_m = 0.0;
  double backoff_speed_mps = 0.15;
  // The swing before the back-off (the amendment's B6-B9): the arm's first joint turns the panel away when it is in
  // the back-off's way, at most backoff_swing_rad per back-off (0: no swing) at backoff_swing_radps.
  double backoff_swing_rad = 0.0;
  double backoff_swing_radps = 0.2;
};

// A worker as the policy and F2 use it: its box's centre and half extents on the ground plane, its velocity, its
// height. detected_standing: perception found it standing (never seen walking: no track).
struct Worker
{
  std::string name;
  Eigen::Vector2d center, half, velocity;
  double height = 0.0;
  bool detected_standing = false;
};

// The world's workers at `now`: the movers and tracks movers_at keeps (by name, at their position now), then the
// standing workers (velocity zero). Box kinds never.
std::vector<Worker> workers_of(const mobile_manipulator_mpc::World & world, double now);

// Phase 5C Task 4 (design D3): the boxes F2 keeps clear of. Per walking worker "reserve/<name>/ahead" (the strip its
// box sweeps along its velocity over reserve_ahead_s: it walks on), "reserve/<name>/stop" (its box: it stops) and
// "reserve/<name>/back" (the strip against its velocity over reserve_back_s: it turns back); per worker in `still`,
// "reserve/<name>/stop" only. Each grown horizontally by clearance_m - arm_margin_m (F2's arm margin: its arm and
// panel then plan at clearance_m), the worker's height, standing on the ground. A strip is aligned with the walk.
std::vector<mobile_manipulator_mpc::ObstacleBox> reservations(const std::vector<Worker> & workers, const std::set<std::string> & still,
                                                              const WorkerConfig & config, double arm_margin_m);

// The back-off amendment's review (M-1): is `point` over the box's footprint, in the box's own frame (a walking
// worker's strip is aligned with the walk)? The height does not count.
bool over_footprint(const mobile_manipulator_mpc::ObstacleBox & box, const Eigen::Vector3d & point);

// Where the seeds' speed share is capped (the slow pass by a standing worker, design G8): the route's points inside
// the rectangle get at most `scale`.
struct SlowZone
{
  Eigen::Vector2d center, half;
  double scale = 1.0;
};
// Per worker in `still`: its box grown by slow_pass_m and the route band's half-width, at slow_pass_scale.
std::vector<SlowZone> slow_zones(const std::vector<Worker> & workers, const std::set<std::string> & still, const WorkerConfig & config);

// What the session hands F2 for its next plans (ClosedLoopStepper::set_worker_inputs): the reserved boxes, the slow
// zones, and how far the boxes were grown beyond the workers' own boxes.
struct WorkerPlanInputs
{
  std::vector<mobile_manipulator_mpc::ObstacleBox> reserved;
  std::vector<SlowZone> slow;
  double grown_m = 0.0;
};
}  // namespace mobile_manipulator_medium
