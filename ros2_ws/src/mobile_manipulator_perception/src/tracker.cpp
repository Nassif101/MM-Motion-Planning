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

// The margin around a shape's square within which its returns count as its own (a voxel and the noise).
constexpr double kCreditMarginM = 0.1;
// Checkpoint 3: a new candidate whose detection lies within track_gate_m of a spot where a worker stood, seen there at
// most kWalkedOffS before, is taken for that worker setting off (its first detection off the spot comes the scan after
// the last on it).
constexpr double kWalkedOffS = 0.5;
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
      !(c.track_candidate_lost_s >= 0.0) || !(c.confirm_s >= 0.0) || c.track_free_rays < 1 || !(c.track_forget_s > 0.0) ||
      !(c.lidar_fov_down_deg >= 0.0) || !(c.lidar_fov_up_deg >= 0.0) || !(c.worker_near_share >= 0.0 && c.worker_near_share <= 1.0))
    throw std::invalid_argument("Tracker: the tracker's settings are out of range");
}

void Tracker::reset()
{
  objects_.clear();
  statics_.clear();
  next_id_ = next_static_id_ = 1;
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
    Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
    Eigen::Vector3d sensor = Eigen::Vector3d::Zero();
    for (const std::size_t i : members) {
      lo = lo.cwiseMin(unexplained.points[i]);
      hi = hi.cwiseMax(unexplained.points[i]);
      centroid += unexplained.points[i].head<2>();
      sensor += unexplained.origins[i];
    }
    centroid /= static_cast<double>(members.size());
    sensor /= static_cast<double>(members.size());
    const Eigen::Vector2d origin = sensor.head<2>();
    const Eigen::Vector2d extent = (hi - lo).head<2>();
    // the least height a worker's cluster shows here: worker_min_height_m, or near the sensor (checkpoint 3) a share of
    // what its view shows of a worker at the cluster's range
    double range = std::numeric_limits<double>::infinity();
    for (const std::size_t i : members) range = std::min(range, (unexplained.points[i].head<2>() - origin).norm());
    constexpr double kDeg = M_PI / 180.0;
    const double shown = std::max(0.0, std::min(c.worker_height_m, sensor.z() + range * std::tan(c.lidar_fov_up_deg * kDeg)) -
                                         std::max(c.track_z_min_m, sensor.z() - range * std::tan(c.lidar_fov_down_deg * kDeg)));
    const double least = std::min(c.worker_min_height_m, c.worker_near_share * shown);
    if (extent.maxCoeff() > c.worker_max_extent_m || hi.z() - lo.z() < least) continue;
    // The worker's footprint, an axis-aligned square as the planners' movers are (Amendment 1: the face seen pushed back
    // along the sensor's ray, so a face switch injects no velocity), axis by axis: where the sensor lies outside the
    // returns' extent, the nearest returns are the near face and the centre lies half the side beyond them; where it
    // lies within (it sees one face, from inside the worker's slab), the centre is the middle of the face's extent.
    // Exact for an axis-aligned square seen whole, with one face in view or two (the Task 8 review's I2: the middle of
    // the extent across the ray was not, with one face in view).
    const double half = 0.5 * c.worker_footprint_m;
    Eigen::Vector2d center;
    for (int a = 0; a < 2; ++a) {
      if (origin(a) < lo(a)) center(a) = lo(a) + half;
      else if (origin(a) > hi(a)) center(a) = hi(a) - half;
      else center(a) = 0.5 * (lo(a) + hi(a));
    }
    // the silhouette's edges across the sensor's ray (the birth's edge rule)
    Eigen::Vector2d ray = centroid - origin;
    ray = ray.norm() > 1e-9 ? Eigen::Vector2d(ray.normalized()) : Eigen::Vector2d::UnitX();
    const Eigen::Vector2d normal(-ray.y(), ray.x());
    double left = std::numeric_limits<double>::infinity(), right = -left;
    Eigen::Vector2d left_point = Eigen::Vector2d::Zero(), right_point = Eigen::Vector2d::Zero();
    // the returns' mean time (the Task 8 review's I3: a scan's batches span its period), as offsets from the first
    // return's (exact when they share one)
    const double t0 = unexplained.t[members.front()];
    double when = 0.0;
    for (const std::size_t i : members) {
      const double across = (unexplained.points[i].head<2>() - origin).dot(normal);
      if (across < left) left = across, left_point = unexplained.points[i].head<2>();
      if (across > right) right = across, right_point = unexplained.points[i].head<2>();
      when += unexplained.t[i] - t0;
    }
    const double height = std::max(c.worker_height_m, hi.z());
    Detection d;
    d.t = t0 + when / static_cast<double>(members.size());
    d.center = Eigen::Vector3d(center.x(), center.y(), 0.5 * height);
    d.size = Eigen::Vector3d(c.worker_footprint_m, c.worker_footprint_m, height);
    // the box handed out covers every return as well (the review's I4: a cluster up to 0.8 m across stuck out of the
    // square); for a worker it is the square
    const Eigen::Vector2d box_lo = (center - Eigen::Vector2d::Constant(half)).cwiseMin(lo.head<2>());
    const Eigen::Vector2d box_hi = (center + Eigen::Vector2d::Constant(half)).cwiseMax(hi.head<2>());
    d.box_offset = Eigen::Vector3d(0.5 * (box_lo + box_hi).x() - center.x(), 0.5 * (box_lo + box_hi).y() - center.y(), 0.0);
    d.box_size = Eigen::Vector3d(box_hi.x() - box_lo.x(), box_hi.y() - box_lo.y(), height);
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

bool Tracker::seen_free(const Object & object, double t, const ScanPoints & clearing) const
{
  // the track's box where it is now (as handed out), from the ground to its top
  const Eigen::Vector3d center = predicted(object, t) + object.box_offset;
  const Eigen::Vector3d half = 0.5 * object.box_size;
  const Eigen::Vector3d lo = center - half, hi = center + half;
  int through = 0;
  for (std::size_t i = 0; i < clearing.size(); ++i) {
    const Eigen::Vector3d & o = clearing.origins[i];
    const Eigen::Vector3d & p = clearing.points[i];
    if (((o.array() < lo.array()) && (p.array() < lo.array())).any() || ((o.array() > hi.array()) && (p.array() > hi.array())).any())
      continue;  // both on one side of the box
    const Eigen::Vector3d ray = p - o;
    const double length = ray.norm();
    if (!(length > config_.clear_margin_m)) continue;
    double enter = 0.0, exit = 1.0;
    for (int a = 0; a < 3; ++a) {
      if (ray(a) == 0.0) {
        if (o(a) < lo(a) || o(a) > hi(a)) exit = -1.0;
        continue;
      }
      double ta = (lo(a) - o(a)) / ray(a), tb = (hi(a) - o(a)) / ray(a);
      if (ta > tb) std::swap(ta, tb);
      enter = std::max(enter, ta);
      exit = std::min(exit, tb);
    }
    // through the box (from outside it) and ending beyond it by the clearing margin: the space it crossed is free
    if (enter > 0.0 && enter < exit && exit * length < length - config_.clear_margin_m) ++through;
    if (through >= config_.track_free_rays) return true;
  }
  return false;
}

TrackerResult Tracker::update(const ScanPoints & unexplained, double t, const VoxelLayer * layer, const ScanPoints * clearing)
{
  if (any_ && !(t > last_t_)) throw std::invalid_argument("Tracker: a scan that does not end after the previous one");
  any_ = true;
  last_t_ = t;
  const PerceptionConfig & c = config_;
  TrackerResult result;
  result.static_points.assign(unexplained.size(), true);
  std::vector<Detection> detections = detect(unexplained);
  std::vector<bool> used(detections.size(), false);

  // detections over a static record, or mostly on voxels the layer has confirmed (the Task 8 review's I4: a static
  // shape the layer knows is neither a candidate nor a track's), are static evidence
  for (std::size_t d = 0; d < detections.size(); ++d) {
    for (Static & s : statics_)
      if (overlaps(detections[d].center, detections[d].size, s.center, s.size)) {
        s.last_seen = t;
        used[d] = true;
      }
    if (used[d] || layer == nullptr) continue;
    std::size_t confirmed = 0;
    for (const std::size_t i : detections[d].points)
      confirmed += layer->state(layer->voxel_of(unexplained.points[i])) == VoxelState::Occupied;
    used[d] = 2 * confirmed >= detections[d].points.size();
  }

  // association: nearest predicted centre (at the detection's time) within the gate, greedy (by distance, then object,
  // then detection)
  std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;  // (distance, object, detection)
  for (std::size_t o = 0; o < objects_.size(); ++o)
    for (std::size_t d = 0; d < detections.size(); ++d) {
      if (used[d]) continue;
      const double distance = (detections[d].center.head<2>() - predicted(objects_[o], detections[d].t).head<2>()).norm();
      if (distance <= c.track_gate_m) pairs.emplace_back(distance, o, d);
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
    object.box_offset = detection.box_offset;
    object.box_size = detection.box_size;
    object.last_seen = detection.t;
    object.missed = 0;
    ++object.scans;
    object.history.push_back({detection.t, detection.center, detection.left, detection.right});
    while (object.history.size() > 2 && detection.t - object.history.front().t > c.track_velocity_window_s)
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
    // birth: the review's M2, as many samples within the fit's window as detections asked for
    if (!object.confirmed && static_cast<int>(object.history.size()) >= c.track_birth_scans &&
        speed >= c.track_min_speed_mps && body.rms <= c.track_fit_rms_m && edges_move) {
      object.confirmed = true;
      // checkpoint 3: born of a worker that stood beside it and has not been seen there since: the worker walked off,
      // its spot goes back to the layer (a shape still there, seen after the candidate appeared, keeps it)
      if (object.from != 0) {
        const auto spot = std::find_if(statics_.begin(), statics_.end(), [&](const Static & s) { return s.id == object.from; });
        if (spot == statics_.end() || spot->last_seen <= object.from_since + 1e-9) {
          result.walked_off.push_back({object.from_lo, object.from_hi, object.from_since});
          if (spot != statics_.end()) statics_.erase(spot);
        }
        object.from = 0;
      }
    }
    if (!object.confirmed && detection.t - object.first_seen >= c.confirm_s - 1e-9) {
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
      // the spot (checkpoint 3): its footprint square and its returns' box, grown by the margin
      const Eigen::Vector2d square = 0.5 * detection.size.head<2>(), box = 0.5 * detection.box_size.head<2>();
      const Eigen::Vector2d box_center = (detection.center + detection.box_offset).head<2>();
      const Eigen::Vector2d margin = Eigen::Vector2d::Constant(kCreditMarginM);
      statics_.push_back({detection.center, detection.size, t, next_static_id_++, true,
                          (detection.center.head<2>() - square).cwiseMin(box_center - box) - margin,
                          (detection.center.head<2>() + square).cwiseMax(box_center + box) + margin});
      remove[o] = true;
      continue;
    }
    for (const std::size_t i : detection.points) result.static_points[i] = false;
  }

  // A candidate missed in two scans running whose returns are still there, no longer a worker-sized cluster (seen up
  // close, partly), is static evidence as well: the static returns within its square grown by kCreditMarginM get the
  // confirmation its detections accumulated (else they would restart it, confirm_s late: a static box ahead of the
  // robot was struck so). Two scans, its own square and not the returns of this scan's new detections (the review's
  // M1: a walking candidate missed once, or beside a new one, is not turned static).
  std::vector<bool> fresh(unexplained.size(), false);  // the returns of the detections that become new candidates
  for (std::size_t d = 0; d < detections.size(); ++d)
    if (!used[d])
      for (const std::size_t i : detections[d].points) fresh[i] = true;
  for (std::size_t o = 0; o < objects_.size(); ++o) {
    if (associated[o] || remove[o] || objects_[o].confirmed) continue;
    Object & object = objects_[o];
    if (++object.missed < 2) continue;
    const Eigen::Vector2d half = 0.5 * object.size.head<2>() + Eigen::Vector2d::Constant(kCreditMarginM);
    StaticCredit credit;
    for (std::size_t i = 0; i < unexplained.size(); ++i) {
      if (!result.static_points[i] || fresh[i]) continue;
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
    Static lost;
    lost.center = object.center;
    lost.size = object.size;
    lost.last_seen = t;
    lost.id = next_static_id_++;
    statics_.push_back(lost);
    remove[o] = true;
  }

  // objects without a detection: candidates are dropped; tracks coast and end when their space is seen free
  // (checkpoint 3: a stopped worker the robot waits beside, no detection up close, kept its full box), else when
  // forgotten out of view
  for (std::size_t o = 0; o < objects_.size(); ++o) {
    if (associated[o] || remove[o]) continue;
    const Object & object = objects_[o];
    const bool gone = object.confirmed
                        ? t - object.last_seen > c.track_forget_s || (clearing != nullptr && seen_free(object, t, *clearing))
                        : t - object.last_seen > c.track_candidate_lost_s;
    if (gone) {
      if (object.confirmed) result.ended.push_back("track/" + std::to_string(object.id));
      remove[o] = true;
    }
  }
  std::vector<Object> kept;
  for (std::size_t o = 0; o < objects_.size(); ++o)
    if (!remove[o]) {
      objects_[o].seen = associated[o];
      kept.push_back(std::move(objects_[o]));
    }
  objects_ = std::move(kept);

  // new candidates, their returns held out
  for (std::size_t d = 0; d < detections.size(); ++d) {
    if (used[d]) continue;
    Object object;
    object.id = next_id_++;
    object.center = detections[d].center;
    object.size = detections[d].size;
    object.box_offset = detections[d].box_offset;
    object.box_size = detections[d].box_size;
    object.first_seen = object.last_seen = detections[d].t;
    object.scans = 1;
    object.seen = true;
    object.history.push_back({detections[d].t, detections[d].center, detections[d].left, detections[d].right});
    // checkpoint 3: beside a spot where a worker stood, seen there until just now: perhaps that worker setting off
    double nearest = std::numeric_limits<double>::infinity();
    for (const Static & s : statics_) {
      const Eigen::Vector2d at = detections[d].center.head<2>();
      if (!s.stood || t - s.last_seen > kWalkedOffS + 1e-9) continue;
      if (((at - s.lo).array() < -c.track_gate_m).any() || ((at - s.hi).array() > c.track_gate_m).any()) continue;
      const double distance = (at - s.center.head<2>()).norm();
      if (distance >= nearest) continue;
      nearest = distance;
      object.from = s.id;
      object.from_since = s.last_seen;
      object.from_lo = s.lo;
      object.from_hi = s.hi;
    }
    objects_.push_back(std::move(object));
    for (const std::size_t i : detections[d].points) result.static_points[i] = false;
  }
  statics_.erase(std::remove_if(statics_.begin(), statics_.end(),
                                [&](const Static & s) { return t - s.last_seen > c.track_coast_s; }),
                 statics_.end());

  // the tracks at the scan's end (the review's I3: from their detections' own times), each box covering its returns
  for (const Object & object : objects_) {
    if (!object.confirmed) continue;
    const double tau = t - object.last_seen;
    Track track;
    track.name = "track/" + std::to_string(object.id);
    track.center = predicted(object, t) + object.box_offset;
    track.size = object.box_size;
    track.velocity = object.velocity * coast_share(tau, c.track_coast_full_s, c.track_coast_s);
    track.stamp = t;
    track.coasting = !object.seen;
    result.tracks.push_back(std::move(track));
  }
  return result;
}
}  // namespace mobile_manipulator_perception
