#pragma once

#include <vector>
#include "mobile_manipulator_routing/types.hpp"

namespace mobile_manipulator_routing
{
// The aligned approach to narrow passages (design 2026-12-03-passage-approach): the geometry of a passage as a route
// crosses it, the poses a route is planned through, and the checks on the legs between them.

// A passage given by hand: the two points where its axis meets its two faces, and its free width. Undirected.
struct GivenPassage
{
  Point2 a, b;
  double width_m = 0.0;
};

// A passage as a route crosses it: `entry` and `far` on its axis, `yaw` from entry to far.
struct Passage
{
  Point2 entry, far;
  double yaw = 0.0, width_m = 0.0;
};

struct ApproachSettings
{
  bool enabled = false;
  double narrow_width_m = 1.25;                // a free width at or below this is a passage (the detection, slice 2)
  double run_in_m = 0.65;                      // the approach pose before the entry
  std::vector<double> run_in_steps_m{0.55, 0.45};  // the shorter run-ins tried when a leg fails, decreasing
  double run_out_m = 0.5;                      // the exit pose past the far side
  double detour_m = 1.0;                       // the joined route's extra length allowed per applied passage
  int max_passages = 4;
  int leg_iterations = 0;  // a leg's Smac iteration cap; 0: twice the first pass's iterations + 4,096
  std::vector<GivenPassage> given_passages;
};

// Throws std::invalid_argument.
void validate(const ApproachSettings & settings);

// The lattice heading nearest to `yaw`, wrapped to [-pi, pi]; the first of equals. Throws std::invalid_argument without
// headings or for a nonfinite yaw.
double nearest_heading(double yaw, const std::vector<double> & lattice_headings);

// On the passage's axis, `run_in_m` before its entry (`run_out_m` past its far side), with the nearest lattice heading.
Pose2 approach_pose(const Passage & passage, double run_in_m, const std::vector<double> & lattice_headings);
Pose2 exit_pose(const Passage & passage, double run_out_m, const std::vector<double> & lattice_headings);

// The given passages the route's polyline crosses, in route order, directed by the crossing; a passage crossed twice
// appears twice. A passage's gate is the segment of `width_m` through the middle of its axis, normal to it; a crossing
// goes from strictly one side of it to strictly the other. A route that starts or ends on the gate has not crossed it.
// Throws std::invalid_argument for a passage without an axis (a == b) or a width.
std::vector<Passage> crossed_passages(const std::vector<Pose2> & route, const std::vector<GivenPassage> & given);

// Whether the two lists cross the same passages in the same order and direction: pairwise, the middles within 0.5 m and
// the axes within 0.5 rad (a crossing found again on another route through the same door lies a cell or two beside).
bool same_crossings(const std::vector<Passage> & a, const std::vector<Passage> & b);

// Whether a position repeats (within 1e-6 m) with another yaw (over 1e-3 rad) anywhere but at the positions allowed:
// the unbroken run of poses at the route's first (last) position.
bool turns_in_place(const std::vector<Pose2> & poses, bool allow_at_start, bool allow_at_end);

// Whether the poses end at `pose` (1e-4 m, 1e-4 rad).
bool ends_at(const std::vector<Pose2> & poses, const Pose2 & pose);

// Whether the polyline is the straight line between the two positions: it starts at `from` and ends at `to` (1e-4 m),
// every pose lies within 0.05 m of the line, every chord within 0.09 rad of its direction (so it only advances).
bool straight_between(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to);

// The same up to `to`'s distance along the line only: what comes after may turn away. A polyline that ends before it is
// checked whole.
bool straight_up_to(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to);

// Whether the pose stands on the passage's axis and faces along it (0.05 m, 0.09 rad).
bool on_axis(const Pose2 & pose, const Passage & passage);

double length_m(const std::vector<Pose2> & poses);
}  // namespace mobile_manipulator_routing
