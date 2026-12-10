#pragma once
// Phase 5B Task 3 (slice 2's geometry check): how much room a passage leaves a qualified pose, with the planner's own
// collision model (B5's CollisionModel::nearest, no margin).
#include <cmath>
#include <functional>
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

// Campaign revision Task 5 (the tilted cells' validity): which arm posture keeps the most room through a passage.
struct PostureSearch
{
  std::vector<int> free = {0, 1, 2, 3, 4, 5};  // the arm joints searched (0 the shoulder pan); the others keep q0's
  Joints lower = Joints::Constant(-M_PI), upper = Joints::Constant(M_PI);  // the joints' ranges (rad)
  int samples = 20000;           // postures drawn evenly from the ranges
  int finalists = 10;            // the best of them, each then improved by random steps
  int refine_steps = 400;        // per finalist, the step shrinking from refine_step_rad to a tenth of it
  double refine_step_rad = 0.15;
  double ds = 0.1;               // the base's steps along the route through the passage
  double lateral_max_m = 0.0;    // the base may keep one sideways offset from the route through the passage, up to this
  double self_room_m = 0.05;     // the panel off the base's bodies and off the model's self links (B5's panel-against-
                                 // arm rows, when the model has them), and the lowest arm point off the floor, at least
  unsigned seed = 1;             // of the search's own random sequence (the same search gives the same postures)
  // a posture the caller refuses is left out (the planner's torque and self-collision rows; the state is the posture
  // with the base at the middle of the span); empty: every posture counts
  std::function<bool(const mobile_manipulator_mpc::State &)> admissible;
};

struct Posture
{
  Joints q;
  double room_m;  // the smallest nearest-obstacle distance of the robot through the passage, the base on the route
  double at_s;    // where on the route it is
  std::string link, obstacle;  // its binding pair
  double lateral_m = 0.0;      // the base's sideways offset from the route (left positive), the same through the passage
};

// The postures with the most room through the passage (the base along the route from s0 to s1 at one sideways offset
// within search.lateral_max_m, no heading offset, the arm held), best first, at most search.finalists: q0 and search.samples random postures are scored, the
// best improved by shrinking random steps. A fixed posture with room is one way through; the best room without any is
// a sign, not a proof, that there is none (a moving arm is not searched). Empty when no posture is admissible.
std::vector<Posture> best_postures(const mobile_manipulator_mpc::CollisionModel & model,
                                   const std::vector<mobile_manipulator_mpc::ObstacleBox> & obstacles,
                                   const mobile_manipulator_mpc::Route & route, double s0, double s1, const Joints & q0,
                                   const PostureSearch & search = {});
}  // namespace mobile_manipulator_medium
