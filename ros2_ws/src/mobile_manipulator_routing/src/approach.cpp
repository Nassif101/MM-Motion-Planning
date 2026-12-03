#include "mobile_manipulator_routing/approach.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>

namespace mobile_manipulator_routing
{
namespace
{
constexpr double kSamePositionM = 1e-6, kTurnRad = 1e-3;
constexpr double kPoseM = 1e-4, kPoseRad = 1e-4;
constexpr double kAxisM = 0.05, kAxisRad = 0.09;
constexpr double kOnGateM = 1e-9;
constexpr double kSamePassageM = 0.5, kSamePassageRad = 0.5;

bool finite(const Point2 & p) { return std::isfinite(p.x) && std::isfinite(p.y); }

double separation(const Pose2 & a, const Pose2 & b) { return std::hypot(b.x - a.x, b.y - a.y); }

Pose2 along_axis(const Point2 & from, double yaw, double distance_m, const std::vector<double> & lattice_headings)
{
  return {from.x + distance_m * std::cos(yaw), from.y + distance_m * std::sin(yaw),
          nearest_heading(yaw, lattice_headings)};
}

struct Crossing
{
  double at = 0.0;  // the route's pose index, with the fraction of the segment
  Passage passage;
};

// The route's crossings of one passage's gate.
void find_crossings(const std::vector<Pose2> & route, const GivenPassage & given, std::vector<Crossing> & out)
{
  const double length = distance(given.a, given.b);
  if (!(length > kPoseM)) throw std::invalid_argument("a given passage has no axis");
  const Point2 axis{(given.b.x - given.a.x) / length, (given.b.y - given.a.y) / length};
  const Point2 middle{0.5 * (given.a.x + given.b.x), 0.5 * (given.a.y + given.b.y)};
  const double half = 0.5 * given.width_m;
  const auto along = [&](const Pose2 & p) { return (p.x - middle.x) * axis.x + (p.y - middle.y) * axis.y; };
  const auto beside = [&](const Pose2 & p) { return (p.y - middle.y) * axis.x - (p.x - middle.x) * axis.y; };

  // Where the route's poses first..last, all on the gate's plane, first lie in the gate.
  const auto first_inside = [&](std::size_t first, std::size_t end) -> std::optional<double> {
    if (std::abs(beside(route[first])) <= half) return static_cast<double>(first);
    for (std::size_t k = first; k < end; ++k) {
      const double b0 = beside(route[k]), b1 = beside(route[k + 1]);
      const double edge = b0 > 0.0 ? half : -half;  // b0 is outside: the edge on its side
      if ((b0 > edge) != (b1 > edge) || b1 == edge) return static_cast<double>(k) + (edge - b0) / (b1 - b0);
    }
    return std::nullopt;
  };

  std::optional<std::size_t> last;  // the last pose off the gate's plane
  for (std::size_t i = 0; i < route.size(); ++i) {
    const double s = along(route[i]);
    if (std::abs(s) <= kOnGateM) continue;
    if (last && (along(route[*last]) < 0.0) != (s < 0.0)) {
      std::optional<double> at;
      if (i - *last > 1) {
        at = first_inside(*last + 1, i - 1);
      } else {
        const double s0 = along(route[*last]), t = s0 / (s0 - s);
        if (std::abs(beside(route[*last]) + t * (beside(route[i]) - beside(route[*last]))) <= half)
          at = static_cast<double>(*last) + t;
      }
      if (at) {
        const bool forward = s > 0.0;
        Crossing crossing;
        crossing.at = *at;
        crossing.passage.entry = forward ? given.a : given.b;
        crossing.passage.far = forward ? given.b : given.a;
        crossing.passage.yaw = forward ? std::atan2(axis.y, axis.x) : std::atan2(-axis.y, -axis.x);
        crossing.passage.width_m = given.width_m;
        out.push_back(crossing);
      }
    }
    last = i;
  }
}

// The unit direction from one position to the other, and positions in its frame.
struct Line
{
  Line(const Pose2 & from, const Pose2 & to)
  : origin{from.x, from.y}, length(separation(from, to)), ux((to.x - from.x) / length), uy((to.y - from.y) / length),
    yaw(std::atan2(uy, ux)) {}
  double along(const Pose2 & p) const { return (p.x - origin.x) * ux + (p.y - origin.y) * uy; }
  double beside(const Pose2 & p) const { return (p.y - origin.y) * ux - (p.x - origin.x) * uy; }
  Point2 origin;
  double length, ux, uy, yaw;
};
}  // namespace

void validate(const ApproachSettings & s)
{
  const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
  if (!positive(s.narrow_width_m) || !positive(s.run_in_m) || !positive(s.run_out_m) || !std::isfinite(s.detour_m) ||
      s.detour_m < 0.0 || s.max_passages < 1 || s.leg_iterations < 0)
    throw std::invalid_argument("invalid passage approach settings");
  double previous = s.run_in_m;
  for (const double step : s.run_in_steps_m) {
    if (!positive(step) || step >= previous)
      throw std::invalid_argument("the passage approach's run-in steps must decrease from run_in_m");
    previous = step;
  }
  for (const auto & p : s.given_passages)
    if (!finite(p.a) || !finite(p.b) || distance(p.a, p.b) <= kPoseM || !positive(p.width_m))
      throw std::invalid_argument("invalid given passage");
}

double nearest_heading(double yaw, const std::vector<double> & lattice_headings)
{
  if (lattice_headings.empty() || !std::isfinite(yaw))
    throw std::invalid_argument("the passage approach needs the lattice's headings and a finite yaw");
  const auto best = std::min_element(lattice_headings.begin(), lattice_headings.end(), [&](double a, double b) {
    return std::abs(wrap_angle(a - yaw)) < std::abs(wrap_angle(b - yaw));
  });
  return wrap_angle(*best);
}

Pose2 approach_pose(const Passage & passage, double run_in_m, const std::vector<double> & lattice_headings)
{
  return along_axis(passage.entry, passage.yaw, -run_in_m, lattice_headings);
}

Pose2 exit_pose(const Passage & passage, double run_out_m, const std::vector<double> & lattice_headings)
{
  return along_axis(passage.far, passage.yaw, run_out_m, lattice_headings);
}

std::vector<Passage> crossed_passages(const std::vector<Pose2> & route, const std::vector<GivenPassage> & given)
{
  std::vector<Crossing> crossings;
  for (const auto & passage : given) find_crossings(route, passage, crossings);
  std::stable_sort(crossings.begin(), crossings.end(), [](const Crossing & a, const Crossing & b) { return a.at < b.at; });
  std::vector<Passage> out;
  out.reserve(crossings.size());
  for (auto & crossing : crossings) out.push_back(std::move(crossing.passage));
  return out;
}

bool same_crossings(const std::vector<Passage> & a, const std::vector<Passage> & b)
{
  return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const Passage & p, const Passage & q) {
    return std::hypot(0.5 * (p.entry.x + p.far.x - q.entry.x - q.far.x),
                      0.5 * (p.entry.y + p.far.y - q.entry.y - q.far.y)) <= kSamePassageM &&
           std::abs(wrap_angle(p.yaw - q.yaw)) <= kSamePassageRad;
  });
}

bool turns_in_place(const std::vector<Pose2> & poses, bool allow_at_start, bool allow_at_end)
{
  if (poses.size() < 2) return false;
  // [begin, end): the pairs (i, i + 1) to check
  std::size_t begin = 0, end = poses.size() - 1;
  if (allow_at_start)
    while (begin < end && separation(poses[begin], poses[begin + 1]) <= kSamePositionM) ++begin;
  if (allow_at_end)
    while (end > begin && separation(poses[end - 1], poses[end]) <= kSamePositionM) --end;
  for (std::size_t i = begin; i < end; ++i)
    if (separation(poses[i], poses[i + 1]) <= kSamePositionM &&
        std::abs(wrap_angle(poses[i + 1].yaw - poses[i].yaw)) > kTurnRad)
      return true;
  return false;
}

bool ends_at(const std::vector<Pose2> & poses, const Pose2 & pose)
{
  return !poses.empty() && separation(poses.back(), pose) <= kPoseM &&
         std::abs(wrap_angle(poses.back().yaw - pose.yaw)) <= kPoseRad;
}

bool straight_up_to(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to)
{
  const Line line(from, to);
  if (poses.size() < 2 || !(line.length > kPoseM) || separation(poses.front(), from) > kPoseM) return false;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    const double chord = separation(poses[i - 1], poses[i]);
    if (chord <= kSamePositionM) continue;
    const double yaw = std::atan2(poses[i].y - poses[i - 1].y, poses[i].x - poses[i - 1].x);
    if (std::abs(wrap_angle(yaw - line.yaw)) > kAxisRad) return false;  // so the route advances along the line
    const double s0 = line.along(poses[i - 1]), s1 = line.along(poses[i]);
    const double t = s1 > line.length ? (line.length - s0) / (s1 - s0) : 1.0;  // the part before `to`
    const double beside = line.beside(poses[i - 1]) + t * (line.beside(poses[i]) - line.beside(poses[i - 1]));
    if (std::abs(beside) > kAxisM) return false;
    if (s1 >= line.length - kPoseM) return true;
  }
  return true;
}

bool straight_between(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to)
{
  if (!straight_up_to(poses, from, to)) return false;
  const Line line(from, to);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (std::abs(line.beside(poses[i])) > kAxisM || line.along(poses[i]) < -kAxisM ||
        line.along(poses[i]) > line.length + kAxisM)
      return false;
    if (i == 0 || separation(poses[i - 1], poses[i]) <= kSamePositionM) continue;
    const double yaw = std::atan2(poses[i].y - poses[i - 1].y, poses[i].x - poses[i - 1].x);
    if (std::abs(wrap_angle(yaw - line.yaw)) > kAxisRad) return false;
  }
  return true;
}

bool on_axis(const Pose2 & pose, const Passage & passage)
{
  const double ux = std::cos(passage.yaw), uy = std::sin(passage.yaw);
  return std::abs((pose.y - passage.entry.y) * ux - (pose.x - passage.entry.x) * uy) <= kAxisM &&
         std::abs(wrap_angle(pose.yaw - passage.yaw)) <= kAxisRad;
}

double length_m(const std::vector<Pose2> & poses)
{
  double length = 0.0;
  for (std::size_t i = 1; i < poses.size(); ++i) length += separation(poses[i - 1], poses[i]);
  return length;
}
}  // namespace mobile_manipulator_routing
