// Spec 3 Task 6 (the review of Tasks 5-6, M5-M7): framework_node's refusals, summary and timing record.
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "mobile_manipulator_plant_ros/framework_options.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mpr = mobile_manipulator_plant_ros;

namespace
{
mmc::CampaignArgs parse(std::vector<std::string> extra)
{
  std::vector<std::string> args{"framework_node", "--scenario", "v2_open_yard_nav", "--mode", "realistic", "--out", "/tmp/x"};
  args.insert(args.end(), extra.begin(), extra.end());
  std::vector<char *> argv;
  for (auto & a : args) argv.push_back(a.data());
  return mmc::parse_campaign_args(static_cast<int>(argv.size()), argv.data());
}
}  // namespace

TEST(FrameworkOptions, AcceptsTheCrossChecksOptions)
{
  EXPECT_NO_THROW(mpr::refuse_options_without_effect(parse({"--routes", "lattice", "--stop-check", "--seed", "2"})));
  EXPECT_NO_THROW(mpr::refuse_options_without_effect(parse({"--perception", "perceived", "--lidar"})));
}

TEST(FrameworkOptions, RefusesOptionsWithoutEffectOverRos)
{
  for (const std::vector<std::string> & extra :
       {std::vector<std::string>{"--map-error", "brace:0.01,0"}, {"--profile", "other.yaml"}, {"--start-nudge", "0.1"},
        {"--movers-no-yield"}})
    EXPECT_THROW(mpr::refuse_options_without_effect(parse(extra)), std::invalid_argument) << extra[0];
  std::vector<std::string> ideal{"framework_node", "--scenario", "x", "--mode", "ideal", "--out", "/tmp/x"};
  std::vector<char *> argv;
  for (auto & a : ideal) argv.push_back(a.data());
  EXPECT_THROW(mpr::refuse_options_without_effect(mmc::parse_campaign_args(static_cast<int>(argv.size()), argv.data())),
               std::invalid_argument);
}

TEST(FrameworkOptions, TheSummaryClaimsNoGroundTruth)
{
  nlohmann::json s{{"plant_contacts", 0}, {"plant_substep_contacts", 0}, {"plant_min_clearance_m", nullptr},
                   {"plant_min_self_clearance_m", 1.0}, {"site_checksum", ""}, {"reached", true},
                   {"goals", {{{"plant_contacts", 0}, {"plant_min_clearance_m", 0.5}, {"time_s", 3.0}}}},
                   {"mover_status", {{{"name", "w1"}, {"walked_m", 0.0}, {"blocked_s", 0.0}, {"triggered", false},
                                      {"finished", false}, {"x", 1.0}}}}};
  const auto r = mpr::without_ground_truth(s);
  for (const char * k : {"plant_contacts", "plant_substep_contacts", "plant_min_clearance_m", "plant_min_self_clearance_m",
                         "site_checksum"})
    EXPECT_TRUE(r.at(k).is_null()) << k;
  EXPECT_TRUE(r.at("goals")[0].at("plant_contacts").is_null());
  EXPECT_TRUE(r.at("goals")[0].at("plant_min_clearance_m").is_null());
  EXPECT_DOUBLE_EQ(r.at("goals")[0].at("time_s").get<double>(), 3.0);
  for (const char * k : {"walked_m", "blocked_s", "triggered", "finished"}) EXPECT_TRUE(r.at("mover_status")[0].at(k).is_null()) << k;
  EXPECT_EQ(r.at("mover_status")[0].at("name"), "w1");
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_EQ(r.at("ground_truth"), "plant_truth.json (the plant bridge)");
}

// The whole-branch review, I4: the worker statistics and the perception audit's figures that need ground truth (the
// contacts, the clearances, the panel's pose, the labels, the movers' status) are null over ROS too.
TEST(FrameworkOptions, TheWorkerAndAuditFiguresFromGroundTruthAreNull)
{
  nlohmann::json s{{"worker_stats", {{{"name", "w1"}, {"contact_ticks_moving", 0}, {"contact_ticks_stopped", 0},
                                      {"stopped_near_s", 0.0}, {"min_robot_m", nullptr}}}},
                   {"perception_audit", {{"occlusion", {{"w1", 3}}}, {"occluded_scans_any", 2}, {"occluded_scans_all", 1},
                                         {"first_return_s", 1.0}, {"detection_delay_s", 0.5}, {"phantom_boxes", 0}}}};
  const auto r = mpr::without_ground_truth(s);
  for (const char * k : {"contact_ticks_moving", "contact_ticks_stopped", "stopped_near_s"})
    EXPECT_TRUE(r.at("worker_stats")[0].at(k).is_null()) << k;
  EXPECT_EQ(r.at("worker_stats")[0].at("name"), "w1");
  for (const char * k : {"occlusion", "occluded_scans_any", "occluded_scans_all", "first_return_s", "detection_delay_s"})
    EXPECT_TRUE(r.at("perception_audit").at(k).is_null()) << k;
  EXPECT_EQ(r.at("perception_audit").at("phantom_boxes"), 0);  // from the perceived world, not ground truth
}

TEST(FrameworkOptions, TheTimingRecordHasTheEntryLag)
{
  mpr::RosPlant::Timing t;
  t.steps = 4;
  t.late_steps = 1;
  t.max_late_s = 0.003;
  t.max_entry_lag_s = 0.014;
  t.sum_entry_lag_s = 0.02;
  const auto r = mpr::timing_record(t);
  EXPECT_EQ(r.at("steps"), 4);
  EXPECT_EQ(r.at("late_steps"), 1);
  EXPECT_DOUBLE_EQ(r.at("max_entry_lag_s").get<double>(), 0.014);
  EXPECT_DOUBLE_EQ(r.at("mean_entry_lag_s").get<double>(), 0.005);
}
