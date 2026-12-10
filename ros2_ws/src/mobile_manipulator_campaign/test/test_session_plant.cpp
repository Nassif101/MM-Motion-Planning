// Spec 3 Task 5: the session's plant behind an interface (SessionPlant, SessionConfig::plant_factory) and
// plant_campaign's options as a function (CampaignArgs), so the framework's ROS node runs the same session code.
#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "mobile_manipulator_campaign/campaign_args.hpp"
#include "mobile_manipulator_campaign/mujoco_plant.hpp"
#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_campaign/session_plant.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;

namespace
{
class CountingPlant : public mmc::MujocoPlant
{
public:
  using MujocoPlant::MujocoPlant;
  int steps = 0;
  void step(const mmm::Control & command, const mmm::CycleOutput & cycle, double t, double dt) override
  {
    ++steps;
    MujocoPlant::step(command, cycle, t, dt);
  }
};

mmc::SessionConfig generated()
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = true;
  return c;
}

// The summary without the keys that measure compute or wall time, at every level (they differ between any two runs).
nlohmann::json without_wall_times(nlohmann::json s)
{
  if (s.is_array())
    for (auto & e : s) e = without_wall_times(e);
  if (!s.is_object()) return s;
  for (auto it = s.begin(); it != s.end();) {
    const std::string & k = it.key();
    if (k.find("wall") != std::string::npos || k.find("solve_s") != std::string::npos || k == "real_time_factor") {
      it = s.erase(it);
    } else {
      it.value() = without_wall_times(it.value());
      ++it;
    }
  }
  return s;
}

mmc::CampaignArgs parse(std::vector<std::string> args)
{
  args.insert(args.begin(), "plant_campaign");
  std::vector<char *> argv;
  for (auto & a : args) argv.push_back(a.data());
  return mmc::parse_campaign_args(static_cast<int>(argv.size()), argv.data());
}
}  // namespace

TEST(SessionPlant, ASessionRunsOnAPlantFromItsFactory)
{
  CountingPlant * made = nullptr;
  mmc::SessionConfig c = generated();
  c.plant_factory = [&](const mmp::RobotProfile & profile, const std::string & site, mmp::PlantMode mode) {
    auto plant = std::make_unique<CountingPlant>(profile, site, mode);
    made = plant.get();
    return std::unique_ptr<mmc::SessionPlant>(std::move(plant));
  };
  mmc::Session with(c), plain(generated());
  with.reset("v2_open_yard_nav", "", std::nullopt, 1);
  plain.reset("v2_open_yard_nav", "", std::nullopt, 1);
  for (int k = 0; k < 50; ++k) {
    with.advance();
    plain.advance();
  }
  ASSERT_NE(made, nullptr);
  EXPECT_GT(made->steps, 0);  // the session steps the factory's plant
  EXPECT_EQ(&with.plant(), made);
  EXPECT_EQ(with.plant().state(), plain.plant().state());  // and runs exactly as on its own MuJoCo plant
  EXPECT_EQ(without_wall_times(with.summary()), without_wall_times(plain.summary()));
}

TEST(CampaignArgs, ParsesPlantCampaignsOptions)
{
  const auto a = parse({"--scenario", "v2_open_yard_nav", "--mode", "realistic", "--routes", "lattice", "--stop-check",
                        "--perception", "perceived", "--lidar", "--scan-decimation", "100", "--seed", "3", "--out", "/tmp/x"});
  EXPECT_EQ(a.scenario, "v2_open_yard_nav");
  EXPECT_EQ(a.config.mode, mmp::PlantMode::Realistic);
  EXPECT_TRUE(a.lattice);
  EXPECT_TRUE(a.config.generated_routes);
  EXPECT_TRUE(a.config.auto_goal);
  EXPECT_TRUE(a.config.stop_check);
  EXPECT_EQ(a.config.perception, mmc::PerceptionCondition::Perceived);
  EXPECT_TRUE(a.config.lidar);
  EXPECT_EQ(a.config.scan_decimation, 100);
  EXPECT_EQ(a.seed, 3u);
  EXPECT_EQ(a.out, "/tmp/x");
  EXPECT_DOUBLE_EQ(a.config.stall_s, 45.0);  // campaigns' default
  const std::vector<std::string> recorded{"--scenario", "v2_open_yard_nav", "--mode", "realistic", "--routes", "lattice",
                                          "--stop-check", "--perception", "perceived", "--lidar", "--scan-decimation",
                                          "100", "--seed", "3"};
  EXPECT_EQ(a.args, recorded);  // everything but --out, into the summary
}

TEST(CampaignArgs, RefusesWhatPlantCampaignRefused)
{
  EXPECT_THROW(parse({"--scenario", "x", "--mode", "realistic", "--out", "/tmp/x", "--bogus"}), std::invalid_argument);
  EXPECT_THROW(parse({"--scenario", "x", "--mode", "sideways", "--out", "/tmp/x"}), std::invalid_argument);
  EXPECT_THROW(parse({"--scenario", "x", "--mode", "realistic", "--out", "/tmp/x", "--routes", "lattice", "--bag", "b"}),
               std::invalid_argument);
}

// The second whole-branch review's I3: the worker policy is the medium layer's. B5 alone asked for it would record the
// option and run without the policy (plant_campaign.py refuses the pair too); without the option, or with it off,
// B5 alone runs as it is.
TEST(CampaignArgs, RefusesTheWorkerPolicyForB5Alone)
{
  const std::vector<std::string> b5 = {"--scenario", "x", "--mode", "realistic", "--out", "/tmp/x", "--b5-only"};
  auto with = [&](const std::string & option) { auto args = b5; args.push_back(option); return args; };
  EXPECT_THROW(parse(with("--worker-policy")), std::invalid_argument);
  auto first = b5;
  first.insert(first.begin(), "--worker-policy");  // in either order
  EXPECT_THROW(parse(first), std::invalid_argument);
  EXPECT_NO_THROW(parse(b5));
  EXPECT_EQ(parse(with("--no-worker-policy")).config.worker_policy, std::optional<bool>(false));
  EXPECT_EQ(parse({"--scenario", "x", "--mode", "realistic", "--out", "/tmp/x", "--worker-policy"}).config.worker_policy,
            std::optional<bool>(true));
}
