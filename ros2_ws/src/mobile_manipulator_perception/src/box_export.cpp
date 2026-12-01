#include "mobile_manipulator_perception/box_export.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <tuple>

namespace mobile_manipulator_perception
{
namespace
{
using Index = Eigen::Vector3i;

auto xyz(const Index & v) { return std::make_tuple(v.x(), v.y(), v.z()); }

int floor_div(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

// A box of grid cells: [lo, hi] inclusive.
struct Cells
{
  Index lo, hi;
};

// Exact cover of sorted, unique grid cells: runs along z, merged along y where the z extent agrees, then along x
// where the y and z extents agree.
std::vector<Cells> merge_exact(const std::vector<Index> & cells)
{
  std::vector<Cells> runs;  // along z, per (x, y)
  for (const Index & c : cells) {
    if (!runs.empty() && runs.back().lo.x() == c.x() && runs.back().lo.y() == c.y() && runs.back().hi.z() + 1 == c.z())
      runs.back().hi.z() = c.z();
    else
      runs.push_back({c, c});
  }
  std::sort(runs.begin(), runs.end(), [](const Cells & a, const Cells & b) {
    return std::make_tuple(a.lo.x(), a.lo.z(), a.hi.z(), a.lo.y()) < std::make_tuple(b.lo.x(), b.lo.z(), b.hi.z(), b.lo.y());
  });
  std::vector<Cells> slabs;  // merged along y, per x
  for (const Cells & r : runs) {
    if (!slabs.empty() && slabs.back().lo.x() == r.lo.x() && slabs.back().lo.z() == r.lo.z() &&
        slabs.back().hi.z() == r.hi.z() && slabs.back().hi.y() + 1 == r.lo.y())
      slabs.back().hi.y() = r.hi.y();
    else
      slabs.push_back(r);
  }
  std::sort(slabs.begin(), slabs.end(), [](const Cells & a, const Cells & b) {
    return std::make_tuple(a.lo.y(), a.hi.y(), a.lo.z(), a.hi.z(), a.lo.x()) <
           std::make_tuple(b.lo.y(), b.hi.y(), b.lo.z(), b.hi.z(), b.lo.x());
  });
  std::vector<Cells> boxes;  // merged along x
  for (const Cells & s : slabs) {
    if (!boxes.empty() && boxes.back().lo.y() == s.lo.y() && boxes.back().hi.y() == s.hi.y() &&
        boxes.back().lo.z() == s.lo.z() && boxes.back().hi.z() == s.hi.z() && boxes.back().hi.x() + 1 == s.lo.x())
      boxes.back().hi.x() = s.hi.x();
    else
      boxes.push_back(s);
  }
  return boxes;
}

double overlap(const Aabb & a, const Aabb & b)
{
  const Eigen::Vector3d extent = (a.hi.cwiseMin(b.hi) - a.lo.cwiseMax(b.lo)).cwiseMax(0.0);
  return extent.prod();
}
}  // namespace

std::vector<Aabb> merge_boxes(std::vector<Index> voxels, double voxel_m, int max_boxes)
{
  if (max_boxes < 1) throw std::invalid_argument("merge_boxes: max_boxes >= 1");
  if (!(voxel_m > 0.0)) throw std::invalid_argument("merge_boxes: voxel_m > 0");
  if (voxels.empty()) return {};
  const auto less = [](const Index & a, const Index & b) { return xyz(a) < xyz(b); };
  const auto same = [](const Index & a, const Index & b) { return xyz(a) == xyz(b); };
  std::vector<Aabb> out;
  // the voxels' own grid, then 2, 4, 8 ... times coarser ones (each a superset) until the boxes fit the cap
  for (int factor = 1; factor <= 4096; factor *= 2) {
    std::vector<Index> cells;
    cells.reserve(voxels.size());
    for (const Index & v : voxels) cells.emplace_back(floor_div(v.x(), factor), floor_div(v.y(), factor), floor_div(v.z(), factor));
    std::sort(cells.begin(), cells.end(), less);
    cells.erase(std::unique(cells.begin(), cells.end(), same), cells.end());
    const std::vector<Cells> merged = merge_exact(cells);
    if (static_cast<int>(merged.size()) > max_boxes) continue;
    const double pitch = voxel_m * factor;
    for (const Cells & c : merged)
      out.push_back({c.lo.cast<double>() * pitch, (c.hi + Index::Ones()).cast<double>() * pitch});
    break;
  }
  if (out.empty()) {  // the limit: the voxels' bounding box
    Index lo = voxels.front(), hi = voxels.front();
    for (const Index & v : voxels) {
      lo = lo.cwiseMin(v);
      hi = hi.cwiseMax(v);
    }
    out.push_back({lo.cast<double>() * voxel_m, (hi + Index::Ones()).cast<double>() * voxel_m});
  }
  std::sort(out.begin(), out.end(), [](const Aabb & a, const Aabb & b) {
    return std::make_tuple(a.lo.x(), a.lo.y(), a.lo.z(), a.hi.x(), a.hi.y(), a.hi.z()) <
           std::make_tuple(b.lo.x(), b.lo.y(), b.lo.z(), b.hi.x(), b.hi.y(), b.hi.z());
  });
  return out;
}

BoxExport::BoxExport(const PerceptionConfig & config) : config_(config) {}

void BoxExport::reset()
{
  previous_.clear();
  next_id_ = 1;
}

std::vector<PerceivedBox> BoxExport::update(const VoxelLayer & layer)
{
  const std::vector<Aabb> boxes = merge_boxes(layer.occupied(), layer.voxel_m(), config_.max_boxes);
  // a box takes the name of the previous box it overlaps most, the largest overlaps first; each name once
  struct Match
  {
    double volume;
    std::size_t box, previous;
  };
  std::vector<Match> matches;
  for (std::size_t i = 0; i < boxes.size(); ++i)
    for (std::size_t j = 0; j < previous_.size(); ++j) {
      const double volume = overlap(boxes[i], previous_[j].box);
      if (volume > 0.0) matches.push_back({volume, i, j});
    }
  std::sort(matches.begin(), matches.end(), [](const Match & a, const Match & b) {
    return std::make_tuple(-a.volume, a.box, a.previous) < std::make_tuple(-b.volume, b.box, b.previous);
  });
  std::vector<std::string> names(boxes.size());
  std::vector<bool> taken(previous_.size(), false);
  for (const Match & m : matches) {
    if (!names[m.box].empty() || taken[m.previous]) continue;
    names[m.box] = previous_[m.previous].name;
    taken[m.previous] = true;
  }
  std::vector<PerceivedBox> out;
  out.reserve(boxes.size());
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    if (names[i].empty()) names[i] = "perceived/" + std::to_string(next_id_++);
    out.push_back({names[i], boxes[i]});
  }
  previous_ = out;
  return out;
}
}  // namespace mobile_manipulator_perception
