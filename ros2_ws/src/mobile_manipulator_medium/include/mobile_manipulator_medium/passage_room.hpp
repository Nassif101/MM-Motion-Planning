#pragma once
// Phase 5B Task 3 (slice 2's geometry check): how much room a passage leaves a qualified pose, with the planner's own
// collision model (B5's CollisionModel::nearest, no margin).
#include <string>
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
  double lateral_step_m = 0.005;  // then refined to refine_step_m around the best offset (Task 3 review M3)
  double refine_step_m = 0.001;
  double yaw_max_rad = 0.3;       // heading offsets from the route's searched, both sides
  double yaw_step_rad = 0.05;
};

struct PassageRoom
{
  double room_m;  // the passage's narrowest best clearance (m; +inf without obstacles, negative: a penetration depth)
  double at_s;    // where on the route it is
  // the narrowest point's best offsets and its binding pair (Task 3 review M5)
  double lateral_m = 0.0, yaw_rad = 0.0;
  std::string link, obstacle;
};

// For each arc length from s0 to s1 (every search.ds), the largest nearest-obstacle distance of the robot with the arm
// at `q` over the sideways and heading offsets searched; the room is the smallest of those over the span (the best the
// pose can keep everywhere through it). The offsets are chosen at each step on their own (the base cannot jump
// sideways between steps), so the room is an upper bound for the fixed pose: right for "no room", optimistic for "has
// room" (Task 3 review M9); the heading grid (yaw_step_rad) can miss a narrow optimum between its points.
PassageRoom passage_room(const mobile_manipulator_mpc::CollisionModel & model,
                         const std::vector<mobile_manipulator_mpc::ObstacleBox> & obstacles,
                         const mobile_manipulator_mpc::Route & route, double s0, double s1, const Joints & q,
                         const PassageSearch & search = {});
}  // namespace mobile_manipulator_medium
