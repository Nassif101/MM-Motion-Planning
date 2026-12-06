#include "mobile_manipulator_perception/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace mobile_manipulator_perception
{
namespace
{
int find(std::vector<int> & parent, int i)
{
  while (parent[i] != i) i = parent[i] = parent[parent[i]];
  return i;
}

// How far a coasting track's velocity carries it in `tau` seconds since its last detection, in seconds of full
// velocity: followed for `full`, then fading linearly to zero at `end`, held from there.
double coasted(double tau, double full, double end)
{
  if (tau <= full) return tau;
  const double fade = end - full, s = std::min(tau, end) - full;
  return full + s - s * s / (2.0 * fade);
}

// The velocity's share at `tau` seconds since the last detection.
double coast_share(double tau, double full, double end)
{
  if (tau <= full) return 1.0;
  return std::max(0.0, 1.0 - (tau - full) / (end - full));
}

bool overlaps(const Eigen::Vector3d & ca, const Eigen::Vector3d & sa, const Eigen::Vector3d & cb, const Eigen::Vector3d & sb)
{
  return std::abs(ca.x() - cb.x()) * 2.0 < sa.x() + sb.x() && std::abs(ca.y() - cb.y()) * 2.0 < sa.y() + sb.y();
}
}  // namespace

Tracker::Tracker(const PerceptionConfig & config) : config_(config)
{
  const PerceptionConfig & c = config_;
  if (!(c.track_z_max_m > c.track_z_min_m) || !(c.track_link_m > 0.0) || !(c.worker_max_extent_m > 0.0) ||
      !(c.worker_min_height_m >= 0.0) || !(c.worker_footprint_m > 0.0) || !(c.worker_height_m > 0.0) ||
      !(c.track_gate_m > 0.0) || c.track_birth_scans < 2 || !(c.track_min_speed_mps > 0.0) ||
      !(c.track_velocity_window_s > 0.0) || !(c.track_fit_rms_m > 0.0) ||
      !(c.track_edge_share >= 0.0 && c.track_edge_share <= 1.0) || c.track_still_scans < 1 || !(c.track_still_speed_mps >= 0.0) ||
      !(c.track_coast_full_s >= 0.0) || !(c.track_coast_s > c.track_coast_full_s) ||
      !(c.track_candidate_lost_s >= 0.0) || !(c.confirm_s >= 0.0))
    throw std::invalid_argument("Tracker: the tracker's settings are out of range");
}

void Tracker::reset()
{
  objects_.clear();
  statics_.clear();
  next_id_ = 1;
  last_t_ = 0.0;
  any_ = false;
}

std::vector<Tracker::Detection> Tracker::detect(const ScanPoints & unexplained) const
{
  const PerceptionConfig & c = config_;
  // The returns in the band, clustered in the horizontal plane: they are binned into kCellM cells, and two cells are
  // linked when their centres are within track_link_m (single linkage over the cells, through a grid of track_link_m
  // buckets; a dense face holds thousands of returns but a few hundred cells: linking the returns themselves cost up
  // to 20 ms a scan on the plant). Deterministic: cells, clusters and members in the order of their first return.
  constexpr double kCellM = 0.05;
  struct PairHash
  {
    std::size_t operator()(const std::pair<long, long> & k) const { return std::hash<long>()(k.first * 73856093L ^ k.second); }
  };
  const auto bin = [](double v, double size) { return static_cast<long>(std::floor(v / size)); };
  std::vector<std::vector<std::size_t>> cells;  // the returns of each occupied cell
  std::vector<Eigen::Vector2d> centres;
  std::unordered_map<std::pair<long, long>, std::size_t, PairHash> cell_index;
  for (std::size_t i = 0; i < unexplained.size(); ++i) {
    const Eigen::Vector3d & p = unexplained.points[i];
    if (p.z() < c.track_z_min_m || p.z() > c.track_z_max_m) continue;
    const std::pair<long, long> key{bin(p.x(), kCellM), bin(p.y(), kCellM)};
    const auto [it, fresh] = cell_index.try_emplace(key, cells.size());
    if (fresh) {
      cells.emplace_back();
      centres.emplace_back((key.first + 0.5) * kCellM, (key.second + 0.5) * kCellM);
    }
    cells[it->second].push_back(i);
  }
  std::unordered_map<std::pair<long, long>, std::vector<int>, PairHash> buckets;  // track_link_m buckets of cells
  for (int k = 0; k < static_cast<int>(cells.size()); ++k)
    buckets[{bin(centres[k].x(), c.track_link_m), bin(centres[k].y(), c.track_link_m)}].push_back(k);
  std::vector<int> parent(cells.size());
  std::iota(parent.begin(), parent.end(), 0);
  const double link2 = c.track_link_m * c.track_link_m;
  for (int k = 0; k < static_cast<int>(cells.size()); ++k) {
    const long bx = bin(centres[k].x(), c.track_link_m), by = bin(centres[k].y(), c.track_link_m);
    for (long dx = -1; dx <= 1; ++dx)
      for (long dy = -1; dy <= 1; ++dy) {
        const auto it = buckets.find({bx + dx, by + dy});
        if (it == buckets.end()) continue;
        for (const int o : it->second) {
          if (o <= k || (centres[o] - centres[k]).squaredNorm() > link2) continue;
          const int ra = find(parent, k), rb = find(parent, o);
          if (ra != rb) parent[std::max(ra, rb)] = std::min(ra, rb);  // the root is the cluster's first cell
        }
      }
  }
  std::vector<std::vector<std::size_t>> clusters;
  std::unordered_map<int, std::size_t> index;
  for (int k = 0; k < static_cast<int>(cells.size()); ++k) {
    const auto [it, fresh] = index.try_emplace(find(parent, k), clusters.size());
    if (fresh) clusters.emplace_back();
    auto & members = clusters[it->second];
    members.insert(members.end(), cells[k].begin(), cells[k].end());
  }
  for (auto & members : clusters) std::sort(members.begin(), members.end());

  std::vector<Detection> out;
  for (const auto & members : clusters) {
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()), hi = -lo;
    Eigen::Vector2d centroid = Eigen::Vector2d::Zero(), origin = Eigen::Vector2d::Zero();
    for (const std::size_t i : members) {
      lo = lo.cwiseMin(unexplained.points[i]);
      hi = hi.cwiseMax(unexplained.points[i]);
      centroid += unexplained.points[i].head<2>();
      origin += unexplained.origins[i].head<2>();
    }
    centroid /= static_cast<double>(members.size());
    origin /= static_cast<double>(members.size());
    const Eigen::Vector2d extent = (hi - lo).head<2>();
    if (extent.maxCoeff() > c.worker_max_extent_m || hi.z() - lo.z() < c.worker_min_height_m) continue;
    // The worker's footprint, an axis-aligned square as the planners' movers are, from the returns of the faces the
    // sensor sees (Amendment 1: one visible face pushed back along the sensor's ray, so a face switch injects no
    // velocity): across the ray its centre is the middle of the returns' extent (a square is centrally symmetric),
    // along it the nearest return plus the square's support in that direction, half the side times |d_x| + |d_y|.
    // Exact for any direction d, whichever faces are seen, as long as the nearest corner and the outline are.
    Eigen::Vector2d ray = centroid - origin;
    ray = ray.norm() > 1e-9 ? Eigen::Vector2d(ray.normalized()) : Eigen::Vector2d::UnitX();
    const Eigen::Vector2d normal(-ray.y(), ray.x());
    double near = std::numeric_limits<double>::infinity();
    double left = std::numeric_limits<double>::infinity(), right = -left;
    for (const std::size_t i : members) {
      const Eigen::Vector2d r = unexplained.points[i].head<2>() - origin;
      near = std::min(near, r.dot(ray));
      left = std::min(left, r.dot(normal));
      right = std::max(right, r.dot(normal));
    }
    const double support = 0.5 * c.worker_footprint_m * (std::abs(ray.x()) + std::abs(ray.y()));
    const Eigen::Vector2d center = origin + ray * (near + support) + normal * (0.5 * (left + right));
    Eigen::Vector2d left_point = Eigen::Vector2d::Zero(), right_point = Eigen::Vector2d::Zero();
    for (const std::size_t i : members) {
      const double across = (unexplained.points[i].head<2>() - origin).dot(normal);
      if (across == left) left_point = unexplained.points[i].head<2>();
      if (across == right) right_point = unexplained.points[i].head<2>();
    }
    const double height = std::max(c.worker_height_m, hi.z());
    Detection d;
    d.center = Eigen::Vector3d(center.x(), center.y(), 0.5 * height);
    d.size = Eigen::Vector3d(c.worker_footprint_m, c.worker_footprint_m, height);
    d.left = left_point;
    d.right = right_point;
    d.points = members;
    out.push_back(std::move(d));
  }
  return out;
}

Eigen::Vector3d Tracker::predicted(const Object & object, double t) const
{
  const double tau = t - object.last_seen;
  if (!object.confirmed) return object.center + object.velocity * tau;
  return object.center + object.velocity * coasted(tau, config_.track_coast_full_s, config_.track_coast_s);
}

template <class Part>
Tracker::Fit Tracker::fit(const std::vector<Sample> & h, Part part)
{
  Fit out;
  if (h.size() < 2 || h.back().t - h.front().t < 1e-6) return out;
  double tm = 0.0;
  Eigen::Vector2d pm = Eigen::Vector2d::Zero();
  for (const Sample & s : h) {
    tm += s.t;
    pm += part(s);
  }
  tm /= static_cast<double>(h.size());
  pm /= static_cast<double>(h.size());
  double stt = 0.0;
  Eigen::Vector2d stp = Eigen::Vector2d::Zero();
  for (const Sample & s : h) {
    stt += (s.t - tm) * (s.t - tm);
    stp += (s.t - tm) * (part(s) - pm);
  }
  out.velocity = stp / stt;
  double residual = 0.0;
  for (const Sample & s : h) residual += (part(s) - (pm + out.velocity * (s.t - tm))).squaredNorm();
  out.rms = std::sqrt(residual / static_cast<double>(h.size()));
  return out;
}

TrackerResult Tracker::update(const ScanPoints & unexplained, double t)
{
  if (any_ && !(t > last_t_)) throw std::invalid_argument("Tracker: a scan that does not end after the previous one");
  any_ = true;
  last_t_ = t;
  const PerceptionConfig & c = config_;
  TrackerResult result;
  result.static_points.assign(unexplained.size(), true);
  std::vector<Detection> detections = detect(unexplained);
  std::vector<bool> used(detections.size(), false);

  // detections over a static record are static evidence
  for (std::size_t d = 0; d < detections.size(); ++d)
    for (Static & s : statics_)
      if (overlaps(detections[d].center, detections[d].size, s.center, s.size)) {
        s.last_seen = t;
        used[d] = true;
      }

  // association: nearest predicted centre within the gate, greedy (by distance, then object, then detection)
  std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;  // (distance, object, detection)
  for (std::size_t o = 0; o < objects_.size(); ++o) {
    const Eigen::Vector3d at = predicted(objects_[o], t);
    for (std::size_t d = 0; d < detections.size(); ++d) {
      if (used[d]) continue;
      const double distance = (detections[d].center.head<2>() - at.head<2>()).norm();
      if (distance <= c.track_gate_m) pairs.emplace_back(distance, o, d);
    }
  }
  std::sort(pairs.begin(), pairs.end());
  std::vector<bool> associated(objects_.size(), false);
  std::vector<bool> remove(objects_.size(), false);
  for (const auto & [distance, o, d] : pairs) {
    if (associated[o] || used[d]) continue;
    associated[o] = used[d] = true;
    Object & object = objects_[o];
    const Detection & detection = detections[d];
    const double previous = object.last_seen;
    object.center = detection.center;
    object.size = detection.size;
    object.last_seen = t;
    ++object.scans;
    object.history.push_back({t, detection.center, detection.left, detection.right});
    while (object.history.size() > 2 && t - object.history.front().t > c.track_velocity_window_s)
      object.history.erase(object.history.begin());
    const Fit body = fit(object.history, [](const Sample & s) { return Eigen::Vector2d(s.center.head<2>()); });
    const Fit left = fit(object.history, [](const Sample & s) { return s.left; });
    const Fit right = fit(object.history, [](const Sample & s) { return s.right; });
    const Eigen::Vector3d fitted(body.velocity.x(), body.velocity.y(), 0.0);
    // a body's silhouette edges move with it; a static shape revealed piece by piece keeps its far edge still
    const double speed = body.velocity.norm();
    const Eigen::Vector2d along = speed > 0.0 ? Eigen::Vector2d(body.velocity / speed) : Eigen::Vector2d::Zero();
    const bool edges_move = std::min(left.velocity.dot(along), right.velocity.dot(along)) >= c.track_edge_share * speed;
    object.still_scans = fitted.norm() < c.track_still_speed_mps ? object.still_scans + 1 : 0;
    object.velocity = object.still_scans >= c.track_still_scans ? Eigen::Vector3d::Zero() : fitted;
    if (!object.confirmed && object.scans >= c.track_birth_scans && speed >= c.track_min_speed_mps &&
        body.rms <= c.track_fit_rms_m && edges_move)
      object.confirmed = true;
    if (!object.confirmed && t - object.first_seen >= c.confirm_s) {
      // it did not move: static evidence from now on, with the confirmation its detections accumulated
      StaticCredit credit;
      credit.since = object.first_seen;
      credit.last = previous;
      credit.hits = object.scans - 1;
      for (const std::size_t i : detection.points) {
        credit.points.points.push_back(unexplained.points[i]);
        credit.points.origins.push_back(unexplained.origins[i]);
        credit.points.t.push_back(unexplained.t[i]);
        credit.points.batch.push_back(unexplained.batch[i]);
      }
      result.turned_static.push_back(std::move(credit));
      statics_.push_back({detection.center, detection.size, t});
      remove[o] = true;
      continue;
    }
    for (const std::size_t i : detection.points) result.static_points[i] = false;
  }

  // A candidate without a detection whose returns are still there, no longer a worker-sized cluster (seen up close,
  // partly), is static evidence as well: the static returns within its footprint grown by track_link_m get the
  // confirmation its detections accumulated (else they would restart it, confirm_s late: a static box ahead of the
  // robot was struck so)
  for (std::size_t o = 0; o < objects_.size(); ++o) {
    if (associated[o] || remove[o] || objects_[o].confirmed) continue;
    const Object & object = objects_[o];
    const Eigen::Vector2d half = 0.5 * object.size.head<2>() + Eigen::Vector2d::Constant(c.track_link_m);
    StaticCredit credit;
    for (std::size_t i = 0; i < unexplained.size(); ++i) {
      if (!result.static_points[i]) continue;
      if (((unexplained.points[i].head<2>() - object.center.head<2>()).cwiseAbs().array() > half.array()).any()) continue;
      credit.points.points.push_back(unexplained.points[i]);
      credit.points.origins.push_back(unexplained.origins[i]);
      credit.points.t.push_back(unexplained.t[i]);
      credit.points.batch.push_back(unexplained.batch[i]);
    }
    if (credit.points.size() == 0) continue;
    credit.since = object.first_seen;
    credit.last = object.last_seen;
    credit.hits = object.scans;
    result.turned_static.push_back(std::move(credit));
    statics_.push_back({object.center, object.size, t});
    remove[o] = true;
  }

  // objects without a detection: tracks coast and end, candidates are dropped
  for (std::size_t o = 0; o < objects_.size(); ++o) {
    if (associated[o] || remove[o]) continue;
    const Object & object = objects_[o];
    if (object.confirmed ? t - object.last_seen > c.track_coast_s : t - object.last_seen > c.track_candidate_lost_s) {
      if (object.confirmed) result.ended.push_back("track/" + std::to_string(object.id));
      remove[o] = true;
    }
  }
  std::vector<Object> kept;
  for (std::size_t o = 0; o < objects_.size(); ++o)
    if (!remove[o]) kept.push_back(std::move(objects_[o]));
  objects_ = std::move(kept);

  // new candidates, their returns held out
  for (std::size_t d = 0; d < detections.size(); ++d) {
    if (used[d]) continue;
    Object object;
    object.id = next_id_++;
    object.center = detections[d].center;
    object.size = detections[d].size;
    object.first_seen = object.last_seen = t;
    object.scans = 1;
    object.history.push_back({t, detections[d].center, detections[d].left, detections[d].right});
    objects_.push_back(std::move(object));
    for (const std::size_t i : detections[d].points) result.static_points[i] = false;
  }
  statics_.erase(std::remove_if(statics_.begin(), statics_.end(),
                                [&](const Static & s) { return t - s.last_seen > c.track_coast_s; }),
                 statics_.end());

  for (const Object & object : objects_) {
    if (!object.confirmed) continue;
    const double tau = t - object.last_seen;
    Track track;
    track.name = "track/" + std::to_string(object.id);
    track.center = predicted(object, t);
    track.size = object.size;
    track.velocity = object.velocity * coast_share(tau, c.track_coast_full_s, c.track_coast_s);
    track.stamp = t;
    track.coasting = tau > 0.0;
    result.tracks.push_back(std::move(track));
  }
  return result;
}
}  // namespace mobile_manipulator_perception
