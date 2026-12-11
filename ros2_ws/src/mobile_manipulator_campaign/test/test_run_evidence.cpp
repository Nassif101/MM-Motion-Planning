// Perception plan Task 6b step 3b (the plant review's F4 and F5): what a run's summary rests on. A contact between two
// 50 Hz samples was invisible to the summary (only the samples were counted), the robot's own pairs had no clearance in
// it, and a run log the disk refused could still be followed by a summary.json that marks the run done.
#include <gtest/gtest.h>

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>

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
  // the reset's sample counts too (the run-evidence review's M-5)
  double smallest = s.plant().truth().min_self_clearance_m, last = smallest;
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

TEST(RunEvidence, AResetReportsThePreviousRunsRefusedLog)
{
  // mutant caught: reset() dropping the previous run's writer, whose destructor swallows a refused close, so a demo
  // server's take (number_logs) ends short and nobody hears of it (the run-evidence review's M-6)
  auto c = realistic();
  c.log_path = "/dev/full";  // opens, then refuses every write
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_FALSE(s.take_previous_log_error().has_value()) << "the first run has no previous log";
  for (int k = 0; k < 10; ++k) s.advance();
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);  // the next run starts: reset's throw would mean nothing changed
  const auto refused = s.take_previous_log_error();
  ASSERT_TRUE(refused.has_value());
  EXPECT_NE(refused->find("run log:"), std::string::npos) << *refused;
  EXPECT_FALSE(s.take_previous_log_error().has_value()) << "taking it clears it";
  EXPECT_TRUE(s.advance()) << "the new run goes on";
}

TEST(RunEvidence, PlantCampaignWritesNoSummaryAfterARefusedLog)
{
  // mutants caught: plant_campaign leaving the close to the session's destructor (which swallows the error) and writing
  // summary.json for a run whose log is short (a short run's frames stay in the writer's buffer until the close); a
  // rerun into an earlier run's directory keeping that run's summary beside the new, short log (the run-evidence
  // review's I-4). The run must fail for the refused log, not for any other reason (I-5).
  const fs::path out = fs::temp_directory_path() / ("run_evidence_" + std::to_string(::getpid()));
  struct Cleanup {
    fs::path path;
    ~Cleanup() { std::error_code ignored; fs::remove_all(path, ignored); }
  } cleanup{out};
  fs::remove_all(out);
  fs::create_directories(out);
  std::ofstream(out / "summary.json") << "{\"reached\": true}\n";  // an earlier run's, done
  fs::create_symlink("/dev/full", out / "run.mmlog");
  const fs::path errors = out / "stderr.txt";
  const std::string command = std::string(PLANT_CAMPAIGN_BIN) + " --scenario v2_open_yard_nav --mode realistic --routes lattice " +
                              "--sim-time-limit 0.5 --seed 1 --out " + out.string() + " > /dev/null 2> " + errors.string();
  const int status = std::system(command.c_str());
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_NE(WEXITSTATUS(status), 0) << "a run whose log the disk refused must fail";
  std::stringstream text;
  text << std::ifstream(errors).rdbuf();
  EXPECT_NE(text.str().find("run log: the file refused a write"), std::string::npos) << "failed for another reason: " << text.str();
  EXPECT_FALSE(fs::exists(out / "summary.json")) << "a summary marks the run done; its log is short";
}

TEST(RunEvidence, PlantCampaignKeepsNoTimingRecordOfAnEarlierRun)
{
  // Phase 6 Task 3 review M6: timing.json is the run's own. A rerun without --profile-timing into an earlier run's
  // directory removes that run's record; with the option the record is written anew beside the summary.
  const fs::path out = fs::temp_directory_path() / ("run_evidence_timing_" + std::to_string(::getpid()));
  struct Cleanup {
    fs::path path;
    ~Cleanup() { std::error_code ignored; fs::remove_all(path, ignored); }
  } cleanup{out};
  fs::remove_all(out);
  fs::create_directories(out);
  std::ofstream(out / "timing.json") << "{\"stale\": true}\n";  // an earlier run's
  const std::string command = std::string(PLANT_CAMPAIGN_BIN) + " --scenario v2_open_yard_nav --mode realistic --routes lattice " +
                              "--sim-time-limit 0.5 --seed 1 --out " + out.string();
  int status = std::system((command + " > /dev/null 2>&1").c_str());
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_TRUE(fs::exists(out / "summary.json")) << "the run did not finish";
  EXPECT_FALSE(fs::exists(out / "timing.json")) << "an earlier run's timing record beside this run's summary";
  status = std::system((command + " --profile-timing > /dev/null 2>&1").c_str());
  ASSERT_TRUE(WIFEXITED(status));
  ASSERT_TRUE(fs::exists(out / "timing.json"));
  const nlohmann::json t = nlohmann::json::parse(std::ifstream(out / "timing.json"));
  EXPECT_FALSE(t.contains("stale"));
  EXPECT_FALSE(t.at("b5").at("cycle_s").empty());
  EXPECT_FALSE(t.at("plant_step_s").empty());
}
