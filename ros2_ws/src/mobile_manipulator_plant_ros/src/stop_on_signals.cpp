// Spec 3 Task 4: SIGINT and SIGTERM set a stop flag.
#include "mobile_manipulator_plant_ros/stop_on_signals.hpp"

#include <csignal>

namespace mobile_manipulator_plant_ros
{
namespace
{
std::atomic<bool> * g_flag = nullptr;
static_assert(std::atomic<bool>::is_always_lock_free, "the flag is set from a signal handler");

extern "C" void set_stop_flag(int)
{
  if (g_flag) g_flag->store(true);
}
}  // namespace

void stop_on_signals(std::atomic<bool> * flag)
{
  g_flag = flag;
  std::signal(SIGINT, set_stop_flag);
  std::signal(SIGTERM, set_stop_flag);
}
}  // namespace mobile_manipulator_plant_ros
