#include "mobile_manipulator_medium/workers.hpp"

namespace mobile_manipulator_medium
{
namespace mmm = mobile_manipulator_mpc;

std::vector<Worker> workers_of(const mmm::World & world, double now)
{
  std::vector<Worker> workers;
  for (const mmm::MoverState & m : world.mover_states(now)) {
    if (m.kind == mmm::MoverState::Kind::Box) continue;
    workers.push_back({m.name, m.center.head<2>(), 0.5 * m.size.head<2>(), m.velocity.head<2>(), m.size.z(), false});
  }
  for (const mmm::StandingWorker & s : world.standing_workers())
    workers.push_back({s.name, s.center.head<2>(), 0.5 * s.size.head<2>(), Eigen::Vector2d::Zero(), s.size.z(), true});
  return workers;
}
}  // namespace mobile_manipulator_medium
