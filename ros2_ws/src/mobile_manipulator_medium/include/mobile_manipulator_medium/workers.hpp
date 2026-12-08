#pragma once
// Phase 5C (workers in the robot's way; docs/superpowers/specs/2026-12-07-phase5c-workers-design.md): who is a worker,
// as the planners see it, and the worker policy's values. A worker is a scenario mover or a perceived track (the
// world's Mover and Track kinds) or a person-sized object perception found standing (design G7); a box a demo user
// placed and F2's own reserved boxes (the Box kind) never are.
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
  double panel_range_m = 1.0;     // the panel is kept this far from workers where there is room (Task 6)
  double still_speed_mps = 0.15;  // below this a worker counts as not walking
  double walk_speed_mps = 0.3;    // a standing worker walks again: above this for walk_s ...
  double walk_s = 0.5;
  double walk_m = 0.3;            // ... or this far from where it stood
  double band_half_m = 0.385;     // "in the way": its box grown by clearance_m meets the route ahead's band of this
                                  // half-width (vertical carry) ...
  double reach_m = 6.0;           // ... within this distance along the route
  double slow_pass_scale = 0.5;   // the speed share at most this where the route band comes within ...
  double slow_pass_m = 1.0;       // ... this distance of a standing worker's box
  double panel_weight = 0.0;      // the panel-distance cost (0: off; Task 6)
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
}  // namespace mobile_manipulator_medium
