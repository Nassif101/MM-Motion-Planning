#include "mobile_manipulator_campaign/worker_policy.hpp"

#include <algorithm>
#include <cmath>

namespace mobile_manipulator_campaign
{
namespace
{
constexpr double kEps = 1e-9;

// The distance from point p to the axis-aligned box (0 inside).
double point_box_distance(const Eigen::Vector2d & p, const Eigen::Vector2d & center, const Eigen::Vector2d & half)
{
  return ((p - center).cwiseAbs() - half).cwiseMax(0.0).norm();
}

// Separating axes for the axis-aligned box against the rectangle around segment a-b (flat ends, half-width w).
bool box_meets_segment_band(const Eigen::Vector2d & a, const Eigen::Vector2d & b, double w, const Eigen::Vector2d & center,
                            const Eigen::Vector2d & half)
{
  const Eigen::Vector2d d = b - a;
  const double length = d.norm();
  if (length < kEps) return false;
  const Eigen::Vector2d u = d / length, n(-u.y(), u.x());
  const Eigen::Vector2d mid = 0.5 * (a + b), offset = center - mid;
  const Eigen::Vector2d band_half(0.5 * length, w);
  // the band's axes: the box's extent along an axis is |axis . ex| hx + |axis . ey| hy
  if (std::abs(offset.dot(u)) > band_half.x() + std::abs(u.x()) * half.x() + std::abs(u.y()) * half.y()) return false;
  if (std::abs(offset.dot(n)) > band_half.y() + std::abs(n.x()) * half.x() + std::abs(n.y()) * half.y()) return false;
  // the box's axes: the band's extent along x is |ux| L/2 + |nx| w
  if (std::abs(offset.x()) > half.x() + std::abs(u.x()) * band_half.x() + std::abs(n.x()) * band_half.y()) return false;
  if (std::abs(offset.y()) > half.y() + std::abs(u.y()) * band_half.x() + std::abs(n.y()) * band_half.y()) return false;
  return true;
}
}  // namespace

bool meets_route_band(const std::vector<Eigen::Vector2d> & route, const Eigen::Vector2d & center, const Eigen::Vector2d & half,
                      double band_half_m, double reach_m)
{
  double along = 0.0;
  for (std::size_t i = 0; i + 1 < route.size() && along < reach_m; ++i) {
    const Eigen::Vector2d a = route[i];
    Eigen::Vector2d b = route[i + 1];
    const double length = (b - a).norm();
    if (length < kEps) continue;
    const bool cut = along + length > reach_m;  // the reach ends inside this piece: flat there too
    if (cut) b = a + (b - a) * ((reach_m - along) / length);
    if (box_meets_segment_band(a, b, band_half_m, center, half)) return true;
    if (!cut && point_box_distance(b, center, half) <= band_half_m) return true;  // rounded at the route's own points
    along += length;
  }
  return false;
}

WorkerPolicy::WorkerPolicy(mobile_manipulator_medium::WorkerConfig config) : config_(config) {}

PolicyOutput WorkerPolicy::update(const PolicyInput & in)
{
  const auto & c = config_;
  PolicyOutput out;
  std::set<std::string> present;
  for (const mobile_manipulator_medium::Worker & w : in.workers) {
    present.insert(w.name);
    State & s = workers_[w.name];
    const double speed = w.velocity.norm();
    if (!s.still) {
      if (w.detected_standing) {
        s.still = true;  // perception already watched it stand for its own confirmation time
      } else if (speed < c.still_speed_mps) {
        if (s.slow_since < 0.0) s.slow_since = in.t;
        s.still = in.t - s.slow_since >= c.still_s - kEps;
      } else {
        s.slow_since = -1.0;
      }
      if (s.still) {
        s.spot = w.center;
        s.half = w.half;
        s.fast_since = -1.0;
      }
    } else {
      if (speed > c.walk_speed_mps) {
        if (s.fast_since < 0.0) s.fast_since = in.t;
      } else {
        s.fast_since = -1.0;
      }
      const bool walked = (w.center - s.spot).norm() > c.walk_m;
      const bool walking = s.fast_since >= 0.0 && in.t - s.fast_since >= c.walk_s - kEps;
      if (walked || walking) s = State{};  // walking again: no longer standing, its block lifts
    }
    if (!s.still) continue;
    out.still.insert(w.name);
    if (!s.blocking)
      s.blocking = meets_route_band(in.route_ahead, s.spot, s.half + Eigen::Vector2d::Constant(c.clearance_m), c.band_half_m, c.reach_m);
  }
  // a worker absent from the input (a track ended, a standing detection withdrawn, a mover gone stale) is forgotten:
  // its block lifts at once (anti-goal 4: no block without a worker behind it)
  for (auto it = workers_.begin(); it != workers_.end();) it = present.count(it->first) ? std::next(it) : workers_.erase(it);

  std::set<std::string> names;
  for (const auto & [name, s] : workers_) {
    if (!s.blocking) continue;
    names.insert(name);
    out.blocks.push_back({name, s.spot, s.half + Eigen::Vector2d::Constant(c.clearance_m)});
  }
  out.blocks_changed = names != last_blocks_;
  last_blocks_ = std::move(names);
  if (out.blocks_changed) no_route_ = false;  // the session searches again on the changed map
  if (out.blocks.empty()) {
    blocked_since_ = -1.0;
    event_sent_ = false;
    no_route_ = false;
  } else if (blocked_since_ < 0.0) {
    blocked_since_ = in.t;
  }
  if (blocked() && no_route_ && !event_sent_ && in.t - blocked_since_ >= c.wait_s - kEps) {
    out.blocked_event = true;
    event_sent_ = true;
  }
  return out;
}

bool WorkerPolicy::may_adopt(double route_length_m, double blocked_remainder_m, double t) const
{
  if (!blocked()) return true;
  const bool much_longer = route_length_m > blocked_remainder_m * (1.0 + config_.detour_ratio) + kEps ||
                           route_length_m > blocked_remainder_m + config_.detour_m + kEps;
  return !much_longer || t - blocked_since_ >= config_.wait_s - kEps;
}

void WorkerPolicy::no_route(double) { no_route_ = blocked(); }

void WorkerPolicy::new_goal()
{
  for (auto & [name, s] : workers_) s.blocking = false;
  last_blocks_.clear();
  blocked_since_ = -1.0;
  no_route_ = event_sent_ = false;
}

void WorkerPolicy::reset()
{
  workers_.clear();
  new_goal();
}
}  // namespace mobile_manipulator_campaign
