#include "mobile_manipulator_campaign/perception_metrics.hpp"

#include <algorithm>
#include <limits>
#include <cmath>
#include <stdexcept>

namespace mobile_manipulator_campaign
{
namespace
{
// The distance between two axis-aligned boxes (0 when they touch or overlap).
double gap(const Eigen::Vector3d & lo_a, const Eigen::Vector3d & hi_a, const Eigen::Vector3d & lo_b, const Eigen::Vector3d & hi_b)
{
  return (lo_a - hi_b).cwiseMax(lo_b - hi_a).cwiseMax(0.0).norm();
}
}  // namespace

TrueObstacle true_obstacle(const mobile_manipulator_navigation::Box & box, const Eigen::Vector3d & center, int geom)
{
  if (mobile_manipulator_navigation::tilted(box)) {
    const Eigen::Vector3d half = mobile_manipulator_navigation::half_extent(box);
    return {box.name, center - half, center + half, geom};
  }
  const double c = std::abs(std::cos(box.yaw)), sn = std::abs(std::sin(box.yaw));
  const Eigen::Vector3d half(0.5 * (c * box.size.x() + sn * box.size.y()), 0.5 * (sn * box.size.x() + c * box.size.y()),
                             0.5 * box.size.z());
  return {box.name, center - half, center + half, geom};
}

PerceptionAudit::PerceptionAudit(std::vector<TrueObstacle> unknown, double tolerance_m, std::vector<TrueMover> movers)
: unknown_(std::move(unknown)), tolerance_(tolerance_m), seen_(unknown_.size()), movers_(std::move(movers)),
  walks_(movers_.size())
{
  if (!std::isfinite(tolerance_) || tolerance_ < 0.0) throw std::invalid_argument("PerceptionAudit: tolerance >= 0");
  for (const TrueObstacle & obstacle : unknown_) shadowed_[obstacle.name];  // Task 10: listed, in range or not
  for (const TrueMover & mover : movers_) shadowed_[mover.name];
}

void PerceptionAudit::on_scan(double t_scan_end, const ScanLabels & labels)
{
  for (std::size_t i = 0; i < unknown_.size(); ++i) {
    if (seen_[i].first_return || unknown_[i].geom < 0) continue;
    if (std::find(labels.geom.begin(), labels.geom.end(), unknown_[i].geom) != labels.geom.end()) seen_[i].first_return = t_scan_end;
  }
  for (std::size_t m = 0; m < movers_.size(); ++m) {
    if (walks_[m].first_return || movers_[m].geom < 0) continue;
    if (std::find(labels.geom.begin(), labels.geom.end(), movers_[m].geom) != labels.geom.end()) walks_[m].first_return = t_scan_end;
  }
}

void PerceptionAudit::on_applied(double t, const std::vector<mobile_manipulator_perception::PerceivedBox> & boxes)
{
  // review I2: the boxes' reach and volume beyond the unknown obstacles (the obstacles do not overlap one another in
  // the scenarios, so the parts inside them add up)
  double total = 0.0, excess = 0.0;
  for (const auto & box : boxes) {
    const Eigen::Vector3d size = (box.box.hi - box.box.lo).cwiseMax(0.0);
    const double volume = size.prod();
    double inside = 0.0;
    for (const TrueObstacle & o : unknown_) {
      const Eigen::Vector3d lo = box.box.lo.cwiseMax(o.lo - Eigen::Vector3d::Constant(tolerance_));
      const Eigen::Vector3d hi = box.box.hi.cwiseMin(o.hi + Eigen::Vector3d::Constant(tolerance_));
      inside += (hi - lo).cwiseMax(0.0).prod();
    }
    total += volume;
    excess += std::max(volume - inside, 0.0);
    if (unknown_.empty()) continue;
    for (int corner = 0; corner < 8; ++corner) {
      const Eigen::Vector3d p((corner & 1) ? box.box.hi.x() : box.box.lo.x(), (corner & 2) ? box.box.hi.y() : box.box.lo.y(),
                              (corner & 4) ? box.box.hi.z() : box.box.lo.z());
      double nearest = std::numeric_limits<double>::infinity();
      for (const TrueObstacle & o : unknown_) nearest = std::min(nearest, (o.lo - p).cwiseMax(p - o.hi).cwiseMax(0.0).norm());
      overreach_max_ = std::max(overreach_max_, nearest);
    }
  }
  excess_m3_max_ = std::max(excess_m3_max_, excess);
  if (total > 0.0) excess_share_max_ = std::max(excess_share_max_, excess / total);
  // a box on an unknown obstacle is its; one on no unknown obstacle is the mover it lies on where the mover is now (the
  // worker perceived), a ghost on a mover's path but not where it is now (Task 9: what a worker left behind), else a
  // phantom (known geometry or the robot)
  ghosts_now_.clear();
  for (const auto & box : boxes) {
    bool on_obstacle = false;
    for (std::size_t i = 0; i < unknown_.size(); ++i) {
      if (gap(box.box.lo, box.box.hi, unknown_[i].lo, unknown_[i].hi) > tolerance_) continue;
      on_obstacle = true;
      if (!seen_[i].first_box) seen_[i].first_box = t;
    }
    if (on_obstacle) continue;
    bool on_mover = false, on_path = false;
    for (std::size_t m = 0; m < movers_.size(); ++m) {
      if (!walks_[m].placed || box.box.lo.z() > movers_[m].size.z()) continue;
      // the mover's footprint grown by the tolerance, as an unknown obstacle's (its faces' voxels lie a voxel and the
      // noise outside it)
      const Eigen::Vector2d half = 0.5 * movers_[m].size.head<2>() + Eigen::Vector2d::Constant(tolerance_);
      const auto overlaps = [&](const Eigen::Vector2d & c) {
        return ((box.box.lo.head<2>() - (c + half)).array() < 0.0).all() && ((c - half - box.box.hi.head<2>()).array() < 0.0).all();
      };
      on_mover = on_mover || overlaps(walks_[m].now);
      on_path = on_path || std::any_of(walks_[m].path.begin(), walks_[m].path.end(), overlaps);
    }
    const Eigen::Vector2d lo = box.box.lo.head<2>(), hi = box.box.hi.head<2>();
    if (on_mover) {
      if (std::none_of(held_.begin(), held_.end(), [&](const auto & h) { return h.first == lo && h.second == hi; }))
        held_.emplace_back(lo, hi);
      continue;
    }
    const bool on_held = std::any_of(held_.begin(), held_.end(), [&](const auto & h) {
      return ((lo - h.second).array() < 0.0).all() && ((h.first - hi).array() < 0.0).all();
    });
    if (on_path && on_held) {  // left behind (a box on the path where nothing held the mover is no ghost)
      ghost_boxes_.insert(box.name);
      ghosts_now_.insert(box.name);
      auto [it, fresh] = ghost_seen_.try_emplace(box.name, t, t);
      it->second.second = t;
    } else {
      phantoms_.insert(box.name);
    }
  }
}

void PerceptionAudit::on_world(double t, const std::vector<std::pair<std::string, Eigen::Vector2d>> & movers,
                               const std::vector<mobile_manipulator_perception::Track> & tracks, const Eigen::Vector2d & robot)
{
  const double dt = any_world_ ? std::max(0.0, t - last_world_t_) : 0.0;
  any_world_ = true;
  last_world_t_ = t;
  std::vector<Eigen::Vector2d> velocity(movers_.size(), Eigen::Vector2d::Zero());
  for (const auto & [name, p] : movers) {
    const auto it = std::find_if(movers_.begin(), movers_.end(), [&](const TrueMover & m) { return m.name == name; });
    if (it == movers_.end()) continue;
    Walk & walk = walks_[static_cast<std::size_t>(it - movers_.begin())];
    if (!walk.placed) walk.start = p;
    if (!walk.moved && (p - walk.start).norm() > 0.05) walk.moved = t;  // it set off (a waiting worker stood until then)
    walk.now = p;
    walk.placed = true;
    if (walk.path.empty() || (walk.path.back() - p).norm() >= 0.05) walk.path.push_back(p);
    walk.recent.emplace_back(t, p);
    while (walk.recent.size() > 2 && t - walk.recent.front().first > 0.2) walk.recent.pop_front();
    const double span = walk.recent.back().first - walk.recent.front().first;
    if (span > 1e-9) velocity[static_cast<std::size_t>(it - movers_.begin())] = (walk.recent.back().second - walk.recent.front().second) / span;
  }
  std::vector<bool> tracked(movers_.size(), false);
  for (const auto & track : tracks) {
    // where B5 has the track now: its centre carried from its stamp by its velocity
    const Eigen::Vector2d at = track.center.head<2>() + track.velocity.head<2>() * (t - track.stamp);
    std::size_t nearest = movers_.size();
    double best = kMatchM;
    for (std::size_t m = 0; m < movers_.size(); ++m) {
      if (!walks_[m].placed) continue;
      const double d = (at - walks_[m].now).norm();
      if (d <= best) best = d, nearest = m;
    }
    if (nearest == movers_.size()) {
      ghost_tracks_.insert(track.name);
      continue;
    }
    tracked[nearest] = true;
    if (!walks_[nearest].first_track && walks_[nearest].moved) walks_[nearest].first_track = t;  // after it set off (M3)
    position_errors_.push_back(best);
    velocity_errors_.push_back((track.velocity.head<2>() - velocity[nearest]).norm());
  }
  for (std::size_t m = 0; m < movers_.size(); ++m)
    if (walks_[m].moved && !tracked[m] && (walks_[m].now - robot).norm() <= kNearM) untracked_near_s_ += dt;
}

bool in_panel_shadow(const Eigen::Vector3d & sensor, const Eigen::Isometry3d & panel_pose, const Eigen::Vector3d & panel_size,
                     const Eigen::Vector3d & point)
{
  // in the panel's frame, the segment's fractions within the box [-size/2, size/2]
  const Eigen::Isometry3d to_panel = panel_pose.inverse();
  const Eigen::Vector3d o = to_panel * sensor, ray = to_panel * point - o, half = 0.5 * panel_size;
  double enter = -std::numeric_limits<double>::infinity(), exit = std::numeric_limits<double>::infinity();
  for (int a = 0; a < 3; ++a) {
    if (ray(a) == 0.0) {
      if (std::abs(o(a)) > half(a)) return false;
      continue;
    }
    double ta = (-half(a) - o(a)) / ray(a), tb = (half(a) - o(a)) / ray(a);
    if (ta > tb) std::swap(ta, tb);
    enter = std::max(enter, ta);
    exit = std::min(exit, tb);
  }
  // through the box and out of it before the point (a point inside the box is the panel's own)
  return std::max(enter, 0.0) < exit && exit < 1.0;
}

void PerceptionAudit::on_occlusion(const Eigen::Vector3d & sensor, const Eigen::Isometry3d & panel_pose,
                                   const Eigen::Vector3d & panel_size,
                                   const std::vector<std::pair<std::string, Eigen::Vector2d>> & movers, double range_m)
{
  const auto count = [&](const std::string & name, const Eigen::Vector3d & lo, const Eigen::Vector3d & hi) {
    const Eigen::Vector3d center = 0.5 * (lo + hi);
    if ((center - sensor).norm() > range_m) return;
    Shadowed & s = shadowed_[name];
    ++s.scans;
    bool any = false, all = in_panel_shadow(sensor, panel_pose, panel_size, center);
    for (int corner = 0; corner < 8; ++corner) {
      const Eigen::Vector3d p((corner & 1) ? hi.x() : lo.x(), (corner & 2) ? hi.y() : lo.y(), (corner & 4) ? hi.z() : lo.z());
      const bool shadowed = in_panel_shadow(sensor, panel_pose, panel_size, p);
      any = any || shadowed;
      all = all && shadowed;
    }
    s.any_corner += any;
    s.all_corners += all;
  };
  for (const TrueObstacle & obstacle : unknown_) count(obstacle.name, obstacle.lo, obstacle.hi);
  for (const auto & [name, p] : movers) {
    const auto it = std::find_if(movers_.begin(), movers_.end(), [&](const TrueMover & m) { return m.name == name; });
    if (it == movers_.end()) continue;
    const Eigen::Vector3d half(0.5 * it->size.x(), 0.5 * it->size.y(), 0.0);
    count(name, Eigen::Vector3d(p.x(), p.y(), 0.0) - half, Eigen::Vector3d(p.x(), p.y(), it->size.z()) + half);
  }
}

void PerceptionAudit::on_hold(const std::string & obstacle)
{
  if (ghosts_now_.count(obstacle)) ++ghost_holds_;
}

nlohmann::json PerceptionAudit::summary() const
{
  nlohmann::json first_return = nlohmann::json::object(), first_box = nlohmann::json::object(), delay = nlohmann::json::object();
  for (std::size_t i = 0; i < unknown_.size(); ++i) {
    const auto value = [](const std::optional<double> & v) { return v ? nlohmann::json(*v) : nlohmann::json(nullptr); };
    first_return[unknown_[i].name] = value(seen_[i].first_return);
    first_box[unknown_[i].name] = value(seen_[i].first_box);
    delay[unknown_[i].name] = seen_[i].first_return && seen_[i].first_box
                                ? nlohmann::json(*seen_[i].first_box - *seen_[i].first_return) : nlohmann::json(nullptr);
  }
  nlohmann::json names = nlohmann::json::array();
  for (const auto & name : phantoms_) {
    if (names.size() == 16) break;
    names.push_back(name);
  }
  nlohmann::json out = {{"phantom_boxes", phantoms_.size()}, {"phantom_names", names}, {"first_return_s", first_return},
                        {"first_box_s", first_box}, {"detection_delay_s", delay}, {"overreach_max_m", overreach_max_},
                        {"excess_m3_max", excess_m3_max_}, {"excess_share_max", excess_share_max_}};
  // Task 10: the panel's shadow
  nlohmann::json occlusion = nlohmann::json::object();
  long any = 0, all = 0;
  for (const auto & [name, sh] : shadowed_) {
    occlusion[name] = {{"scans", sh.scans}, {"any_corner", sh.any_corner}, {"all_corners", sh.all_corners}};
    any += sh.any_corner;
    all += sh.all_corners;
  }
  out["occlusion"] = occlusion;
  out["occluded_scans_any"] = any;
  out["occluded_scans_all"] = all;
  if (movers_.empty()) return out;
  // Task 9
  const auto value = [](const std::optional<double> & v) { return v ? nlohmann::json(*v) : nlohmann::json(nullptr); };
  nlohmann::json workers = nlohmann::json::object();
  for (std::size_t m = 0; m < movers_.size(); ++m) {
    const Walk & w = walks_[m];
    // the detection delay runs from the first return of the walking worker: its first return or its setting off,
    // whichever came later (a worker standing in view is perceived static until it walks, as the plan's rule has it)
    std::optional<double> from = w.first_return;
    if (from && w.moved) from = std::max(*from, *w.moved);
    workers[movers_[m].name] = {{"first_return_s", value(w.first_return)}, {"moved_s", value(w.moved)},
                                {"first_track_s", value(w.first_track)},
                                {"detection_delay_s", from && w.first_track && *w.first_track >= *from
                                                        ? nlohmann::json(*w.first_track - *from) : nlohmann::json(nullptr)}};
  }
  const auto stats = [](std::vector<double> v) {
    if (v.empty()) return nlohmann::json{{"mean", nullptr}, {"p95", nullptr}, {"samples", 0}};
    std::sort(v.begin(), v.end());
    double sum = 0.0;
    for (const double x : v) sum += x;
    return nlohmann::json{{"mean", sum / static_cast<double>(v.size())},
                          {"p95", v[std::min(v.size() - 1, static_cast<std::size_t>(0.95 * static_cast<double>(v.size())))]},
                          {"samples", v.size()}};
  };
  const auto first16 = [](const std::set<std::string> & s) {
    nlohmann::json a = nlohmann::json::array();
    for (const auto & n : s) {
      if (a.size() == 16) break;
      a.push_back(n);
    }
    return a;
  };
  out["workers"] = workers;
  out["track_position_error_m"] = stats(position_errors_);
  out["track_velocity_error_mps"] = stats(velocity_errors_);
  out["ghost_tracks"] = ghost_tracks_.size();
  out["ghost_track_names"] = first16(ghost_tracks_);
  out["ghost_boxes"] = ghost_boxes_.size();
  out["ghost_box_names"] = first16(ghost_boxes_);
  out["ghost_holds"] = ghost_holds_;
  double longest = 0.0;
  for (const auto & [name, seen] : ghost_seen_) longest = std::max(longest, seen.second - seen.first);
  out["ghost_box_longest_s"] = longest;
  out["untracked_near_s"] = untracked_near_s_;
  return out;
}
}  // namespace mobile_manipulator_campaign
