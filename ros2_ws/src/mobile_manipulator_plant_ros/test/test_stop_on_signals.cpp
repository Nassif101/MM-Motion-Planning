// Spec 3 Task 4: the bridge stops on SIGINT and SIGTERM by a flag, not by the signal killing it.
#include <gtest/gtest.h>

#include <csignal>

#include "mobile_manipulator_plant_ros/stop_on_signals.hpp"

namespace mpr = mobile_manipulator_plant_ros;

TEST(StopOnSignals, InterruptAndTerminateSetTheFlag)
{
  std::atomic<bool> stop{false};
  mpr::stop_on_signals(&stop);
  ASSERT_EQ(std::raise(SIGINT), 0);  // without the handler the default action ends the test process
  EXPECT_TRUE(stop.load());
  stop = false;
  ASSERT_EQ(std::raise(SIGTERM), 0);
  EXPECT_TRUE(stop.load());
  mpr::stop_on_signals(nullptr);  // the whole-branch review, M3: no pointer to this stack frame left behind
  ASSERT_EQ(std::raise(SIGINT), 0);  // handled (no flag), not the default action
}
