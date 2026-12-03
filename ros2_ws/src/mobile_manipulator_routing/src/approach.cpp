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
  const Point2 axis{(given.b.x - given.a.x) / length, (given.b.y - given.a.y) / length};
  const Point2 middle{0.5 * (given.a.x + given.b.x), 0.5 * (given.a.y + given.b.y)};
  const auto along = [&](const Pose2 & p) { return (p.x - middle.x) * axis.x + (p.y - middle.y) * axis.y; };
  const auto beside = [&](const Pose2 & p) { return (p.y - middle.y) * axis.x - (p.x - middle.x) * axis.y; };

  std::optional<std::size_t> last;  // the last pose off the gate
  for (std::size_t i = 0; i < route.size(); ++i) {
    const double s = along(route[i]);
    if (std::abs(s) <= kOnGateM) continue;
    if (last && (along(route[*last]) < 0.0) != (s < 0.0)) {
      // between the two poses, or at the pose on the gate when there is one
      Crossing crossing;
      double offset = 0.0;
      if (i - *last > 1) {
        crossing.at = static_cast<double>(i - 1);
        offset = beside(route[i - 1]);
      } else {
        const double s0 = along(route[*last]), t = s0 / (s0 - s);
        crossing.at = static_cast<double>(*last) + t;
        offset = beside(route[*last]) + t * (beside(route[i]) - beside(route[*last]));
      }
      if (std::abs(offset) <= 0.5 * given.width_m) {
        const bool forward = s > 0.0;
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
  if (lattice_headings.empty()) throw std::invalid_argument("the passage approach needs the lattice's headings");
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

bool straight_between(const std::vector<Pose2> & poses, const Pose2 & from, const Pose2 & to)
{
  const double length = separation(from, to);
  if (poses.empty() || length <= kPoseM) return false;
  const double ux = (to.x - from.x) / length, uy = (to.y - from.y) / length, yaw = std::atan2(uy, ux);
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (std::abs((poses[i].y - from.y) * ux - (poses[i].x - from.x) * uy) > kAxisM) return false;
    if (i == 0 || separation(poses[i - 1], poses[i]) <= kSamePositionM) continue;
    const double chord = std::atan2(poses[i].y - poses[i - 1].y, poses[i].x - poses[i - 1].x);
    if (std::abs(wrap_angle(chord - yaw)) > kAxisRad) return false;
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
