#include "mobile_manipulator_medium/passage_room.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <random>

namespace mobile_manipulator_medium
{
namespace mmm = mobile_manipulator_mpc;

PassageRoom passage_room(const mmm::CollisionModel & model, const std::vector<mmm::ObstacleBox> & obstacles,
                         const mmm::Route & route, double s0, double s1, const Joints & q, const PassageSearch & search)
{
  PassageRoom out{std::numeric_limits<double>::infinity(), s0, 0.0, 0.0, {}, {}};
  if (obstacles.empty()) return out;
  const int ns = std::max(1, static_cast<int>(std::ceil((s1 - s0) / search.ds - 1e-9)));
  const int nl = static_cast<int>(std::round(search.lateral_max_m / search.lateral_step_m));
  const int ny = static_cast<int>(std::round(search.yaw_max_rad / search.yaw_step_rad));
  for (int i = 0; i <= ns; ++i) {
    const double s = std::clamp(s0 + i * (s1 - s0) / ns, 0.0, route.length());
    const Eigen::Vector2d p = route.at(s);
    const double heading = route.heading_at(s);
    const Eigen::Vector2d normal(-std::sin(heading), std::cos(heading));
    PassageRoom best{-std::numeric_limits<double>::infinity(), s, 0.0, 0.0, {}, {}};
    auto probe = [&](double lateral, double yaw) {
      mmm::State x = mmm::State::Zero();
      x.head<2>() = p + lateral * normal;
      x(2) = heading + yaw;
      x.tail<6>() = q;
      const auto near = model.nearest(x, obstacles);
      if (near && near->distance > best.room_m) best = {near->distance, s, lateral, yaw, near->link, near->obstacle};
    };
    for (int l = -nl; l <= nl; ++l)
      for (int y = -ny; y <= ny; ++y) probe(l * search.lateral_step_m, y * search.yaw_step_rad);
    // refine sideways around the best (Task 3 review M3: the coarse grid under-reported a centred gap by half a step)
    const double l0 = best.lateral_m, y0 = best.yaw_rad;
    const int nr = static_cast<int>(std::round(search.lateral_step_m / search.refine_step_m));
    for (int r = -nr; r <= nr; ++r) probe(l0 + r * search.refine_step_m, y0);
    if (best.room_m < out.room_m) out = best;
  }
  return out;
}

std::vector<Posture> best_postures(const mmm::CollisionModel & model, const std::vector<mmm::ObstacleBox> & obstacles,
                                   const mmm::Route & route, double s0, double s1, const Joints & q0,
                                   const PostureSearch & search)
{
  // the base's poses through the passage, from the span's middle outwards (the obstacle is usually there, and a
  // posture that meets it is given up at once)
  const int ns = std::max(1, static_cast<int>(std::ceil((s1 - s0) / search.ds - 1e-9)));
  struct Base {double s; Eigen::Vector2d p, normal; double heading;};
  std::vector<Base> bases;
  for (int i = 0; i <= ns; ++i) {
    const double s = std::clamp(s0 + i * (s1 - s0) / ns, 0.0, route.length());
    const double heading = route.heading_at(s);
    bases.push_back({s, route.at(s), Eigen::Vector2d(-std::sin(heading), std::cos(heading)), heading});
  }
  const double middle = 0.5 * (s0 + s1);
  std::stable_sort(bases.begin(), bases.end(), [&](const Base & a, const Base & b) {
    return std::abs(a.s - middle) < std::abs(b.s - middle);
  });
  const auto state_at = [&](const Base & base, const Joints & q, double lateral) {
    mmm::State x = mmm::State::Zero();
    x.head<2>() = base.p + lateral * base.normal;
    x(2) = base.heading;
    x.tail<6>() = q;
    return x;
  };
  // the room of `q` with the base `lateral` beside the route, given up (nullopt) as soon as it is not above `floor`
  const auto score = [&](const Joints & q, double lateral, double floor) -> std::optional<Posture> {
    Posture out{q, std::numeric_limits<double>::infinity(), s0, {}, {}, lateral};
    for (const auto & base : bases) {
      const auto near = model.nearest(state_at(base, q, lateral), obstacles);
      if (!near) continue;
      if (near->distance < out.room_m) out = {q, near->distance, base.s, near->link, near->obstacle, lateral};
      if (!(out.room_m > floor)) return std::nullopt;
    }
    return out;
  };
  // off its own base, the floor and the model's self links (collision.self_links; none: not checked), and admitted
  // by the caller
  const auto standing = [&](const Joints & q) {
    const mmm::State x = state_at(bases.front(), q, 0.0);
    if (model.panel_base_distance(x) < search.self_room_m || model.floor_distance(x) < search.self_room_m) return false;
    const auto self = model.nearest_self(x);
    if (self && self->distance < search.self_room_m) return false;
    return !search.admissible || search.admissible(x);
  };
  std::vector<Posture> best;  // best first, at most search.finalists
  const size_t keep = static_cast<size_t>(std::max(1, search.finalists));
  const auto offer = [&](const Joints & q, double lateral) {
    const double floor = best.size() < keep ? -std::numeric_limits<double>::infinity() : best.back().room_m;
    const auto scored = score(q, lateral, floor);
    if (!scored || !standing(q)) return;
    best.insert(std::upper_bound(best.begin(), best.end(), *scored,
                                 [](const Posture & a, const Posture & b) {return a.room_m > b.room_m;}), *scored);
    if (best.size() > keep) best.pop_back();
  };
  offer(q0, 0.0);
  const bool sideways = search.lateral_max_m > 0.0;
  if (sideways) {  // the start posture beside the route too, every 0.05 m (a posture given on purpose may need it)
    const int steps = static_cast<int>(std::floor(search.lateral_max_m / 0.05 + 1e-9));
    for (int l = 1; l <= steps; ++l) {
      offer(q0, 0.05 * l);
      offer(q0, -0.05 * l);
    }
  }
  if (search.free.empty() && !sideways) return best;
  std::mt19937 random(search.seed);
  std::uniform_real_distribution<double> even(0.0, 1.0);
  for (int n = 0; n < search.samples; ++n) {
    Joints q = q0;
    for (int j : search.free) q(j) = search.lower(j) + even(random) * (search.upper(j) - search.lower(j));
    offer(q, sideways ? (2.0 * even(random) - 1.0) * search.lateral_max_m : 0.0);
  }
  std::normal_distribution<double> normal(0.0, 1.0);
  for (auto & posture : best) {
    for (int n = 0; n < search.refine_steps; ++n) {
      const double step = search.refine_step_rad * (1.0 - 0.9 * n / std::max(1, search.refine_steps));
      Joints q = posture.q;
      for (int j : search.free) q(j) = std::clamp(q(j) + step * normal(random), search.lower(j), search.upper(j));
      // a radian of an arm joint moves the panel about as far as a metre of the base does
      const double lateral = sideways ? std::clamp(posture.lateral_m + step * normal(random), -search.lateral_max_m,
                                                   search.lateral_max_m) : 0.0;
      const auto scored = score(q, lateral, posture.room_m);
      if (scored && standing(q)) posture = *scored;
    }
  }
  std::stable_sort(best.begin(), best.end(), [](const Posture & a, const Posture & b) {return a.room_m > b.room_m;});
  return best;
}
}  // namespace mobile_manipulator_medium
