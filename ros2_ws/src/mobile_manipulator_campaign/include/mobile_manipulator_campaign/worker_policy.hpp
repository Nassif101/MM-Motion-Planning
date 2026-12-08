#pragma once
// Phase 5C Task 3 (design D1, docs/superpowers/specs/2026-12-07-phase5c-workers-design.md): the worker policy. Pure
// logic on the session's worker view, once per medium cycle:
// - who is standing still (slower than still_speed_mps for still_s, or found standing by perception), with hysteresis:
//   a standing worker walks again only above walk_speed_mps for walk_s or walk_m from where it stood, so a speed that
//   flickers does not make the block come and go;
// - which standing workers are in the way: the worker's box grown by clearance_m meets the route ahead's band
//   (band_half_m) within reach_m. Such a worker blocks the route (a RouteBlock for the route map) for as long as it
//   stands there, whatever route the robot takes meanwhile;
// - the ladder's timers: while blocked, a route that is not much longer than the blocked remainder may be adopted at
//   once, a long way round only wait_s after the block began; a search that finds nothing makes one "blocked" event at
//   wait_s. The goal is never failed here.
// Deterministic: the result depends only on the inputs given, in order.
#include <map>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_medium/workers.hpp"

namespace mobile_manipulator_campaign
{
// A standing worker in the way: its box where it came to stand, grown by clearance_m (centre and half extents).
struct RouteBlock
{
  std::string worker;
  Eigen::Vector2d center, half;
};

struct PolicyInput
{
  double t = 0.0;
  std::vector<mobile_manipulator_medium::Worker> workers;
  std::vector<Eigen::Vector2d> route_ahead;  // from the robot, along the tracked route (empty: no route)
};

struct PolicyOutput
{
  std::vector<RouteBlock> blocks;  // every standing worker that came into the way, while it stands (by name)
  std::set<std::string> still;     // the standing workers, in the way or not (F2: stop boxes and slow zones)
  bool blocks_changed = false;     // the session rebuilds the worker layer and re-plans
  bool blocked_event = false;      // once per blocked episode: wait_s passed and the search found no route
};

// True when the axis-aligned box (centre, half extents) meets the band of half-width `band_half_m` around `route`
// within `reach_m` along it. The band ends flat at the route's first point (a box wholly behind the robot is not ahead)
// and where the reach cuts it; it is rounded at the route's other points.
bool meets_route_band(const std::vector<Eigen::Vector2d> & route, const Eigen::Vector2d & center, const Eigen::Vector2d & half,
                      double band_half_m, double reach_m);

class WorkerPolicy
{
public:
  explicit WorkerPolicy(mobile_manipulator_medium::WorkerConfig config);
  PolicyOutput update(const PolicyInput & in);
  // A route found while blocked: adoptable at once if it is not longer than the blocked remainder by more than
  // detour_ratio or detour_m, else only from wait_s after the block began. Not blocked: always.
  bool may_adopt(double route_length_m, double blocked_remainder_m, double t) const;
  void no_route(double t);  // the search found nothing: "blocked" at wait_s (cleared when the blocks change)
  void new_goal();          // blocks, timers and episodes restart; the stillness history stays
  void reset();             // everything clears
  bool blocked() const { return blocked_since_ >= 0.0; }

private:
  struct State
  {
    bool still = false, blocking = false;
    double slow_since = -1.0, fast_since = -1.0;  // -1: not running
    Eigen::Vector2d spot = Eigen::Vector2d::Zero();  // where it came to stand
    Eigen::Vector2d half = Eigen::Vector2d::Zero();
  };
  mobile_manipulator_medium::WorkerConfig config_;
  std::map<std::string, State> workers_;
  std::set<std::string> last_blocks_;
  double blocked_since_ = -1.0;  // the blocked episode's start (-1: not blocked)
  bool no_route_ = false, event_sent_ = false;
};
}  // namespace mobile_manipulator_campaign
