#include "mobile_manipulator_medium/passage_room.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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
}  // namespace mobile_manipulator_medium
