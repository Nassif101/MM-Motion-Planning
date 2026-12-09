// Spec 3 Task 4: SIGINT and SIGTERM set a stop flag.
#include "mobile_manipulator_plant_ros/stop_on_signals.hpp"

#include <csignal>

namespace mobile_manipulator_plant_ros
{
namespace
{
// the whole-branch review, M3: the pointer itself atomic, loaded once in the handler
std::atomic<std::atomic<bool> *> g_flag{nullptr};
static_assert(std::atomic<bool>::is_always_lock_free, "the flag is set from a signal handler");
static_assert(std::atomic<std::atomic<bool> *>::is_always_lock_free, "the pointer is read in a signal handler");

extern "C" void set_stop_flag(int)
{
  if (std::atomic<bool> * flag = g_flag.load()) flag->store(true);
}
}  // namespace

void stop_on_signals(std::atomic<bool> * flag)
{
  g_flag.store(flag);
  struct sigaction action = {};
  action.sa_handler = set_stop_flag;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);
}
}  // namespace mobile_manipulator_plant_ros
