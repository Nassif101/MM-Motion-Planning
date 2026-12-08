#pragma once
// Perception plan Task 4: what the perception produced, handed to the planners after the simulated latency. The
// session pushes each scan's PerceptionUpdate; every control cycle the plant adapter applies the latest update that is
// due (t_scan_end + latency <= t) to the planners' world: its perceived boxes replace the world's perceived set, its
// tracks become movers with their own velocity (Task 9), its standing workers the world's annotations (phase 5C Task 2).
// The route layer of a due update waits for the session
// (take_route), which owns the route planner.
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "mobile_manipulator_mpc/world.hpp"
#include "mobile_manipulator_perception/types.hpp"
#include "mobile_manipulator_routing/grid.hpp"

namespace mobile_manipulator_campaign
{
class PerceptionFeed
{
public:
  // std::invalid_argument for a negative or non-finite latency.
  explicit PerceptionFeed(double latency_s);
  // In scan order: std::invalid_argument for an update that does not end after the last one pushed.
  void push(mobile_manipulator_perception::PerceptionUpdate update);
  // Every control cycle. Updates that became due take effect (the latest wins); then the current boxes and tracks
  // are written to `world` whether or not anything changed: each goal's executor starts from a world without them.
  void apply(mobile_manipulator_mpc::World & world, double t);
  // The route layer of the latest update that became due since the last call, once.
  std::optional<std::vector<mobile_manipulator_routing::Cell>> take_route();
  // What the planners have now, and when its scan ended (nothing applied yet: empty, -1).
  const std::vector<mobile_manipulator_perception::PerceivedBox> & boxes() const { return boxes_; }
  const std::vector<mobile_manipulator_perception::Track> & tracks() const { return tracks_; }
  const std::vector<mobile_manipulator_perception::StandingDetection> & standing() const { return standing_; }
  double applied_scan_end() const { return applied_scan_end_; }
  std::uint64_t applied() const { return applied_; }  // updates that took effect
  void reset();

private:
  double latency_;
  std::deque<mobile_manipulator_perception::PerceptionUpdate> pending_;
  std::vector<mobile_manipulator_perception::PerceivedBox> boxes_;
  std::vector<mobile_manipulator_perception::Track> tracks_;
  std::vector<mobile_manipulator_perception::StandingDetection> standing_;  // phase 5C Task 2
  std::vector<std::string> ended_;  // tracks of the previous applied update that the current one no longer has
  std::optional<std::vector<mobile_manipulator_routing::Cell>> route_;
  double last_pushed_ = 0.0, applied_scan_end_ = -1.0;
  bool any_pushed_ = false;
  std::uint64_t applied_ = 0;
};
}  // namespace mobile_manipulator_campaign
