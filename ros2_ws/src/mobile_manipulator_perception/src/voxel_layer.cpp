#include "mobile_manipulator_perception/voxel_layer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <tuple>

namespace mobile_manipulator_perception
{
namespace
{
// Voxel indices are packed 21 bits a coordinate (offset by 2^20): +-52 km at 5 cm.
constexpr std::int64_t kOffset = 1 << 20;
constexpr std::uint64_t kMask = (1u << 21) - 1;
constexpr int kBlock = 8;  // a block is 8 x 8 x 8 voxels

Eigen::Vector3i block_of(const Eigen::Vector3i & v)
{
  const auto down = [](int a) { return a >= 0 ? a / kBlock : -((-a + kBlock - 1) / kBlock); };
  return {down(v.x()), down(v.y()), down(v.z())};
}

// The cells of a grid of pitch `cell` that the segment a -> b passes through, in order (Amanatides and Woo); `visit`
// gets each cell's index and returns false to stop.
template <class Visit>
void traverse(const Eigen::Vector3d & a, const Eigen::Vector3d & b, double cell, Visit visit)
{
  Eigen::Vector3i index, step, last;
  Eigen::Vector3d t_max, t_delta;
  const Eigen::Vector3d d = b - a;
  for (int i = 0; i < 3; ++i) {
    index(i) = static_cast<int>(std::floor(a(i) / cell));
    last(i) = static_cast<int>(std::floor(b(i) / cell));
    if (d(i) > 0.0) {
      step(i) = 1;
      t_max(i) = ((index(i) + 1) * cell - a(i)) / d(i);
      t_delta(i) = cell / d(i);
    } else if (d(i) < 0.0) {
      step(i) = -1;
      t_max(i) = (index(i) * cell - a(i)) / d(i);
      t_delta(i) = -cell / d(i);
    } else {
      step(i) = 0;
      t_max(i) = t_delta(i) = std::numeric_limits<double>::infinity();
    }
  }
  // the number of cell boundaries crossed bounds the walk whatever the rounding at the end point
  int remaining = std::abs(last.x() - index.x()) + std::abs(last.y() - index.y()) + std::abs(last.z() - index.z());
  for (;;) {
    if (!visit(index)) return;
    if (remaining-- <= 0) return;
    const int axis = t_max.x() <= t_max.y() ? (t_max.x() <= t_max.z() ? 0 : 2) : (t_max.y() <= t_max.z() ? 1 : 2);
    index(axis) += step(axis);
    t_max(axis) += t_delta(axis);
  }
}
}  // namespace

VoxelLayer::VoxelLayer(const PerceptionConfig & config) : config_(config)
{
  if (!(config_.voxel_m > 0.0) || !(config_.range_m > 0.0) || !(config_.z_max_m > config_.z_min_m) ||
      !(config_.confirm_s >= 0.0) || !(config_.gap_s >= 0.0) || !(config_.decay_s > 0.0) || config_.clear_scans < 1 || config_.confirm_hits < 1 || !(config_.clear_margin_m >= 0.0))
    throw std::invalid_argument("VoxelLayer: invalid configuration");
}

std::uint64_t VoxelLayer::key(const Eigen::Vector3i & v)
{
  return ((static_cast<std::uint64_t>(v.x() + kOffset) & kMask) << 42) |
         ((static_cast<std::uint64_t>(v.y() + kOffset) & kMask) << 21) | (static_cast<std::uint64_t>(v.z() + kOffset) & kMask);
}

Eigen::Vector3i VoxelLayer::unkey(std::uint64_t k)
{
  return {static_cast<int>(static_cast<std::int64_t>((k >> 42) & kMask) - kOffset),
          static_cast<int>(static_cast<std::int64_t>((k >> 21) & kMask) - kOffset),
          static_cast<int>(static_cast<std::int64_t>(k & kMask) - kOffset)};
}

Eigen::Vector3i VoxelLayer::voxel_of(const Eigen::Vector3d & point) const
{
  return {static_cast<int>(std::floor(point.x() / config_.voxel_m)), static_cast<int>(std::floor(point.y() / config_.voxel_m)),
          static_cast<int>(std::floor(point.z() / config_.voxel_m))};
}

VoxelState VoxelLayer::state(const Eigen::Vector3i & voxel) const
{
  const auto it = cells_.find(key(voxel));
  return it == cells_.end() ? VoxelState::Unobserved : it->second.state;
}

std::vector<Eigen::Vector3i> VoxelLayer::occupied() const
{
  std::vector<Eigen::Vector3i> voxels;
  for (const auto & [k, cell] : cells_)
    if (cell.state == VoxelState::Occupied) voxels.push_back(unkey(k));
  std::sort(voxels.begin(), voxels.end(), [](const Eigen::Vector3i & a, const Eigen::Vector3i & b) {
    return std::make_tuple(a.x(), a.y(), a.z()) < std::make_tuple(b.x(), b.y(), b.z());
  });
  return voxels;
}

void VoxelLayer::clear()
{
  cells_.clear();
  blocks_.clear();
  any_ = false;
  last_t_ = 0.0;
  ++revision_;
}

// A ray passed through `voxel` in the scan at t.
void VoxelLayer::pass(const Eigen::Vector3i & voxel, double t, bool & changed)
{
  const auto it = cells_.find(key(voxel));
  if (it == cells_.end()) return;
  Cell & cell = it->second;
  if (cell.state != VoxelState::Candidate && cell.state != VoxelState::Occupied) return;
  if (cell.last_hit == t || cell.last_miss == t) return;  // hit in this scan, or already counted for it
  cell.last_miss = t;
  if (cell.state == VoxelState::Candidate) {
    cell.state = VoxelState::Free;  // an unconfirmed return that rays now pass through
    return;
  }
  if (++cell.misses >= config_.clear_scans) {
    cell.state = VoxelState::Free;
    changed = true;
  }
}

void VoxelLayer::integrate(const ScanPoints & clearing, const ScanPoints & occupied, double t)
{
  if (any_ && t < last_t_) throw std::invalid_argument("VoxelLayer: a scan earlier than the last one");
  any_ = true;
  last_t_ = t;
  bool changed = false;
  const double range2 = config_.range_m * config_.range_m;

  // 1. the hits
  for (std::size_t i = 0; i < occupied.size(); ++i) {
    const Eigen::Vector3d & p = occupied.points[i];
    if (p.z() < config_.z_min_m || p.z() > config_.z_max_m) continue;
    if ((p - occupied.origins[i]).squaredNorm() > range2) continue;
    const Eigen::Vector3i voxel = voxel_of(p);
    Cell & cell = cells_[key(voxel)];
    if (cell.state == VoxelState::Unobserved || cell.state == VoxelState::Free) {
      cell = Cell{};
      cell.state = VoxelState::Candidate;
      cell.first_hit = t;
      cell.hits = 1;
      blocks_.insert(key(block_of(voxel)));
    } else if (cell.state == VoxelState::Candidate && t - cell.last_hit > config_.gap_s) {
      cell.first_hit = t;  // the streak broke
      cell.hits = 1;
    } else if (cell.last_hit != t) {
      ++cell.hits;  // once a scan, however many of its returns end here
    }
    cell.last_hit = t;
    cell.misses = 0;
    if (cell.state == VoxelState::Candidate && cell.hits >= config_.confirm_hits && t - cell.first_hit >= config_.confirm_s) {
      cell.state = VoxelState::Occupied;
      changed = true;
    }
  }

  // 2. the rays: blocks first, voxels only inside blocks that hold a candidate or occupied voxel
  if (!blocks_.empty()) {
    const double block_m = kBlock * config_.voxel_m;
    for (std::size_t i = 0; i < clearing.size(); ++i) {
      const Eigen::Vector3d & origin = clearing.origins[i];
      Eigen::Vector3d ray = clearing.points[i] - origin;
      const double length = ray.norm();
      // short of the end by the margin (the surface's own voxels and the range noise around it), at most to the range
      const double reach = std::min(length - config_.clear_margin_m, config_.range_m);
      if (!(reach > 0.0)) continue;
      ray /= length;
      const Eigen::Vector3d end = origin + ray * reach;
      traverse(origin, end, block_m, [&](const Eigen::Vector3i & block) {
        if (!blocks_.count(key(block))) return true;
        // the part of the ray inside this block (slab test), walked voxel by voxel
        double t0 = 0.0, t1 = reach;
        for (int a = 0; a < 3; ++a) {
          const double lo = block(a) * block_m, hi = lo + block_m;
          if (ray(a) == 0.0) {
            if (origin(a) < lo || origin(a) >= hi) return true;
            continue;
          }
          double ta = (lo - origin(a)) / ray(a), tb = (hi - origin(a)) / ray(a);
          if (ta > tb) std::swap(ta, tb);
          t0 = std::max(t0, ta);
          t1 = std::min(t1, tb);
        }
        if (t1 <= t0) return true;
        const Eigen::Vector3i this_block = block;
        traverse(origin + ray * t0, origin + ray * t1, config_.voxel_m, [&](const Eigen::Vector3i & voxel) {
          if (block_of(voxel) == this_block) pass(voxel, t, changed);
          return true;
        });
        return true;
      });
    }
  }

  // 3. decay, and the blocks that no longer hold anything to clear
  for (auto it = cells_.begin(); it != cells_.end();) {
    Cell & cell = it->second;
    if (cell.state == VoxelState::Occupied && t - cell.last_hit > config_.decay_s) {
      it = cells_.erase(it);  // forgotten: unobserved again
      changed = true;
      continue;
    }
    if (cell.state == VoxelState::Candidate && t - cell.last_hit > config_.gap_s) {
      it = cells_.erase(it);
      continue;
    }
    ++it;
  }
  if (changed) ++revision_;
  // rebuild the block index when cells left it (cheap: the layer holds the unexplained world only)
  std::unordered_set<std::uint64_t> blocks;
  for (const auto & [k, cell] : cells_)
    if (cell.state == VoxelState::Candidate || cell.state == VoxelState::Occupied) blocks.insert(key(block_of(unkey(k))));
  blocks_.swap(blocks);
}
}  // namespace mobile_manipulator_perception
