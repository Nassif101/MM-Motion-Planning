#pragma once
// Phase 5B Task 3 (slice 2's geometry check): how much room a passage leaves a qualified pose, with the planner's own
// collision model (B5's CollisionModel::nearest, no margin).
#include <vector>

#include "mobile_manipulator_medium/problem.hpp"
#include "mobile_manipulator_mpc/collision.hpp"
#include "mobile_manipulator_mpc/route.hpp"

namespace mobile_manipulator_medium
{
struct PassageSearch
{
  double ds = 0.05;               // the base's steps along the route through the passage
  double lateral_max_m = 0.25;    // sideways offsets from the route searched, both sides
  double lateral_step_m = 0.005;
  double yaw_max_rad = 0.3;       // heading offsets from the route's searched, both sides
  double yaw_step_rad = 0.05;
};

struct PassageRoom
{
  double room_m;  // the passage's narrowest best clearance (m; +inf without obstacles, negative: no pose fits)
  double at_s;    // where on the route it is
};

// For each arc length from s0 to s1 (every search.ds), the largest nearest-obstacle distance of the robot with the arm
// at `q` over the sideways and heading offsets searched; the room is the smallest of those over the span (the best the
// pose can keep everywhere through it).
PassageRoom passage_room(const mobile_manipulator_mpc::CollisionModel & model,
                         const std::vector<mobile_manipulator_mpc::ObstacleBox> & obstacles,
                         const mobile_manipulator_mpc::Route & route, double s0, double s1, const Joints & q,
                         const PassageSearch & search = {});
}  // namespace mobile_manipulator_medium
