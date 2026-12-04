// Perception plan Task 6b step 3b (the plant review's F4 and F5): what a run's summary rests on. A contact between two
// 50 Hz samples was invisible to the summary (only the samples were counted), the robot's own pairs had no clearance in
// it, and a run log the disk refused could still be followed by a summary.json that marks the run done.
#include <gtest/gtest.h>

#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <string>

#include "mobile_manipulator_campaign/session.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;
namespace fs = std::filesystem;

namespace
{
mmc::SessionConfig realistic()
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  return c;  // auto_goal: the scenario's destination
}
}  // namespace

TEST(RunEvidence, TheSummaryCarriesTheSubstepContactsAndTheSmallestSelfClearance)
{
  // mutants caught: either key missing from the summary; the self-clearance taken from the last sample only (the run's
  // smallest over every sample is compared, and the arm moves during the run, so the two differ)
  mmc::Session s(realistic());
  s.reset("v2_door_then_beam_nav", "", std::nullopt, 1);  // the panel on edge for the gate, then lowered for the beam
  double smallest = std::numeric_limits<double>::infinity(), last = smallest;
  while (s.time() < 60.0 && s.advance()) {
    last = s.plant().truth().min_self_clearance_m;
    smallest = std::min(smallest, last);
  }
  ASSERT_TRUE(std::isfinite(smallest)) << "the panel never came within the plant's self-clearance reach";
  ASSERT_LT(smallest, last) << "the case must move the arm closer and away again to tell the minimum from the last sample";
  const auto summary = s.summary();
  ASSERT_TRUE(summary.contains("plant_substep_contacts"));
  EXPECT_EQ(summary.at("plant_substep_contacts").get<long>(), s.plant().plant().substep_contacts());
  ASSERT_TRUE(summary.contains("plant_min_self_clearance_m"));
  ASSERT_FALSE(summary.at("plant_min_self_clearance_m").is_null());
  EXPECT_DOUBLE_EQ(summary.at("plant_min_self_clearance_m").get<double>(), smallest);
}

TEST(RunEvidence, ALogTheDiskRefusesFailsTheSessionsClose)
{
  // mutant caught: close_log swallowing the writer's error (as the writer's destructor must)
  auto c = realistic();
  c.log_path = "/dev/full";  // opens, then refuses every write
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  for (int k = 0; k < 10; ++k) s.advance();
  EXPECT_THROW(s.close_log(), std::runtime_error);
}

TEST(RunEvidence, PlantCampaignWritesNoSummaryAfterARefusedLog)
{
  // mutant caught: plant_campaign leaving the close to the session's destructor (which swallows the error) and writing
  // summary.json for a run whose log is short. A short run's frames stay in the writer's buffer until the close.
  const fs::path out = fs::temp_directory_path() / ("run_evidence_" + std::to_string(::getpid()));
  fs::remove_all(out);
  fs::create_directories(out);
  fs::create_symlink("/dev/full", out / "run.mmlog");
  const std::string command = std::string(PLANT_CAMPAIGN_BIN) + " --scenario v2_open_yard_nav --mode realistic --routes lattice " +
                              "--sim-time-limit 0.5 --seed 1 --out " + out.string() + " > /dev/null 2>&1";
  const int status = std::system(command.c_str());
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_NE(WEXITSTATUS(status), 0) << "a run whose log the disk refused must fail";
  EXPECT_FALSE(fs::exists(out / "summary.json")) << "a summary marks the run done; its log is short";
  fs::remove_all(out);
}
