// The plant session (MuJoCo plant plan Task 8): resets, goals, events, frames, the run log and the summary.
#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <set>
#include <sstream>
#include <tuple>

#include "mobile_manipulator_campaign/closed_loop_case.hpp"
#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_plant/frames.hpp"
#include "mobile_manipulator_plant/run_log.hpp"
#include "mobile_manipulator_mpc/model.hpp"
#include "mobile_manipulator_mpc/replay.hpp"
#include "mobile_manipulator_mpc/tracking_model.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;
namespace mmm = mobile_manipulator_mpc;
using json = nlohmann::json;

namespace
{
bool has_geom_prefix(const mjModel * m, const std::string & prefix)
{
  for (int g = 0; g < m->ngeom; ++g) {
    const char * name = mj_id2name(m, mjOBJ_GEOM, g);
    if (name && std::string(name).rfind(prefix, 0) == 0) return true;
  }
  return false;
}
mmc::SessionConfig ideal()
{
  mmc::SessionConfig c;
  c.queue_frames = true;
  return c;
}
// A goal 2 m ahead of the open yard's start, in the open
mobile_manipulator_navigation::Pose2 ahead(const mmc::Session & s)
{
  const auto & x = s.start_state();
  return {x(0) + 2.0 * std::cos(x(2)), x(1) + 2.0 * std::sin(x(2)), x(2)};
}
}  // namespace

TEST(Session, ListsTheV2Scenarios)
{
  const auto names = mmc::Session::list_scenarios();
  EXPECT_NE(std::find(names.begin(), names.end(), "v2_open_yard_nav"), names.end());
  EXPECT_NE(std::find(names.begin(), names.end(), "v2_worker_crossing_nav"), names.end());
}

TEST(Session, ResetToOtherScenarioLeavesNothingBehind)
{
  mmc::Session s(ideal());
  s.reset("v2_worker_crossing_nav", "", std::nullopt, 1);
  ASSERT_TRUE(has_geom_prefix(s.plant().plant().model(), "mover/"));
  for (int k = 0; k < 25; ++k) s.step_cycle();
  EXPECT_GT(s.time(), 0.4);
  s.reset("v2_open_yard_nav", "", std::nullopt, 2);
  EXPECT_FALSE(has_geom_prefix(s.plant().plant().model(), "mover/"));
  EXPECT_FALSE(has_geom_prefix(s.plant().plant().model(), "scenario/"));
  EXPECT_DOUBLE_EQ(s.time(), 0.0);
  EXPECT_TRUE(s.take_events().empty());
  const auto frames = s.take_frames();
  ASSERT_FALSE(frames.empty());
  mmp::FrameType type{};
  json h;
  std::vector<std::vector<float>> b;
  size_t consumed = 0;
  ASSERT_TRUE(mmp::decode(frames.front(), type, h, b, consumed));
  EXPECT_EQ(type, mmp::FrameType::Hello);
  EXPECT_EQ(h.at("scenario"), "v2_open_yard_nav");
}

TEST(Session, EmitsGoalReached)
{
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  int cycles = 0;
  while (s.step_cycle() && cycles < 2000) ++cycles;
  const auto events = s.take_events();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().at("event"), "goal_reached");
  EXPECT_FALSE(s.active());
  const auto frames = s.take_frames();
  const size_t states = std::count_if(frames.begin(), frames.end(), [](const std::string & f) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t consumed = 0;
    return mmp::decode(f, type, h, b, consumed) && type == mmp::FrameType::State;
  });
  EXPECT_EQ(static_cast<int>(states), cycles);  // one per stepped cycle
}

TEST(Session, SummaryHasProfileFields)
{
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 3);
  s.set_goal(ahead(s));
  while (s.step_cycle()) {
  }
  const json r = s.summary();
  EXPECT_EQ(r.at("plant_profile"), "mujoco-ideal");
  EXPECT_EQ(r.at("seed"), 3);
  EXPECT_EQ(r.at("cell"), "v2_open_yard_nav");
  EXPECT_FALSE(r.at("site_checksum").get<std::string>().empty());
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_GT(r.at("real_time_factor").get<double>(), 0.0);
  for (const char * key : {"end_status", "time_s", "b5_cycles", "following_cycles", "fallbacks", "min_clearance_m",
                           "plant_min_clearance_m", "plant_contacts", "host", "start_perturbation", "goals", "stall_s"})
    EXPECT_TRUE(r.contains(key)) << key;
}

TEST(Session, SeedsPerturbTheStart)
{
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const auto a = s.start_state();
  s.reset("v2_open_yard_nav", "", std::nullopt, 2);
  const auto b = s.start_state();
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const auto c = s.start_state();
  EXPECT_EQ(a, c);  // the same seed, the same start
  EXPECT_NE(a.head<3>(), b.head<3>());
  EXPECT_LE((a.head<2>() - b.head<2>()).cwiseAbs().maxCoeff(), 0.002);
  EXPECT_LE(std::abs(a(2) - b(2)), 0.002);
}

TEST(Session, WritesARunLog)
{
  auto config = ideal();
  config.log_path = (std::filesystem::temp_directory_path() / "test_session.mmlog").string();
  {
    mmc::Session s(config);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    for (int k = 0; k < 50; ++k) s.step_cycle();
  }
  mmp::RunLogReader r(config.log_path);
  EXPECT_EQ(r.header().at("scenario"), "v2_open_yard_nav");
  std::string frame;
  int n = 0;
  while (r.next(frame)) ++n;
  EXPECT_GE(n, 50);
  std::filesystem::remove(config.log_path);
}

TEST(Session, ATimeoutIsATimeoutEvent)
{
  // the record's end_status is B5's last status (as medium_bench closed); the event says the run timed out
  auto config = ideal();
  config.timeout_s = 1.0;
  mmc::Session s(config);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  while (s.step_cycle()) {
  }
  const auto events = s.take_events();
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().at("event"), "timeout");
  EXPECT_TRUE(s.summary().at("timed_out").get<bool>());
}

TEST(Session, CommandsBeforeResetThrow)
{
  // a demo client may click a goal before choosing a scenario: an error, not a crash
  mmc::Session s(ideal());
  EXPECT_THROW(s.set_goal({1.0, 2.0, 0.0}), std::logic_error);
  EXPECT_THROW(s.move_body("reserved/0", {0.0, 0.0, 0.9}, 0.0), std::logic_error);
  EXPECT_FALSE(s.step_cycle());
}

TEST(Session, LogStaysOpenForGoalsAfterTheLast)
{
  // a goal clicked after the run's goals ended keeps logging (the log closes at the next reset or the end)
  const auto path = std::filesystem::temp_directory_path() / "session_after_last.mmlog";
  auto c = ideal();
  c.log_path = path.string();
  {
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    s.set_goal(ahead(s));
    while (s.step_cycle()) {
    }
    const auto x = s.plant().state();
    s.set_goal({x(0) + 1.0 * std::cos(x(2)), x(1) + 1.0 * std::sin(x(2)), x(2)});
    int cycles = 0;
    EXPECT_NO_THROW(while (s.step_cycle() && cycles < 2000) ++cycles);
    EXPECT_GT(cycles, 0);
  }
  mmp::RunLogReader log(path.string());
  std::string frame;
  int reached = 0;
  while (log.next(frame)) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    ASSERT_TRUE(mmp::decode(frame, type, h, b, used));
    reached += type == mmp::FrameType::Event && h.at("event") == "goal_reached";
  }
  EXPECT_EQ(reached, 2);  // both goals in the one log
  std::filesystem::remove(path);
}

namespace
{
std::string bytes_of(const std::filesystem::path & p)
{
  std::ifstream in(p, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
std::string run_logged(const std::string & name, uint64_t seed)
{
  const auto path = std::filesystem::temp_directory_path() / name;
  auto c = ideal();
  c.log_path = path.string();
  {
    mmc::Session s(c);  // the medium layer on (E2 covers F2 logs)
    s.reset("v2_open_yard_nav", "", std::nullopt, seed);
    s.set_goal(ahead(s));
    while (s.step_cycle()) {
    }
  }
  const std::string b = bytes_of(path);
  std::filesystem::remove(path);
  return b;
}
}  // namespace

TEST(Session, SameSeedSameLogBytes)
{
  // E2 for run logs: nothing of the wall clock (solve times) in the frames
  const std::string a = run_logged("e2_a.mmlog", 4), b = run_logged("e2_b.mmlog", 4);
  ASSERT_GT(a.size(), 1000u);
  EXPECT_TRUE(a == b);
}

// Campaign revision Task 4 (design 5.3): the Hello tells the viewers a tilted box's orientation as "rpy": [roll,
// pitch, yaw]; an upright box's entry is what it was, so old logs and old clients read the same.
TEST(Session, TheHelloCarriesRpyOnlyForATiltedBox)
{
  mmc::Session s(ideal());
  s.reset("tilt_fixture_nav", "", std::nullopt, 1);
  json hello;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    std::vector<std::vector<float>> b;
    size_t used = 0;
    json h;
    if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Hello) hello = h;
  }
  ASSERT_FALSE(hello.is_null());
  const auto keys = [](const json & box) {
    std::set<std::string> out;
    for (const auto & item : box.items()) out.insert(item.key());
    return out;
  };
  const auto box = [&](const std::string & name) {
    for (const auto & b : hello.at("boxes"))
      if (b.at("name") == name) return b;
    ADD_FAILURE() << "no box " << name;
    return json(json::object());
  };
  EXPECT_EQ(keys(box("yawed_pallet")), (std::set<std::string>{"center", "name", "size", "yaw"}));
  EXPECT_DOUBLE_EQ(box("yawed_pallet").at("yaw").get<double>(), 0.6);
  EXPECT_EQ(keys(box("tilted_crate")), (std::set<std::string>{"center", "name", "rpy", "size", "yaw"}));
  EXPECT_EQ(box("tilted_crate").at("rpy"), json({0.2, 0.3, 0.0}));
  EXPECT_EQ(box("tilted_beam").at("rpy"), json({0.15, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(box("tilted_beam").at("center")[2].get<double>(), 1.6);  // the centre it turns about
  size_t with_rpy = 0;
  for (const auto & b : hello.at("boxes")) with_rpy += b.contains("rpy");
  EXPECT_EQ(with_rpy, 2u);  // no site box, and not the pallet
}

TEST(Session, HelloCarriesProvenance)
{
  auto c = ideal();
  c.provenance = {{"git_commit", "abc123"}};
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  json hello;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    std::vector<std::vector<float>> b;
    size_t used = 0;
    json h;
    if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Hello) hello = h;
  }
  ASSERT_FALSE(hello.is_null());
  EXPECT_EQ(hello.at("provenance").at("git_commit"), "abc123");
  EXPECT_EQ(hello.at("profile_sha256").get<std::string>().size(), 64u);
  EXPECT_EQ(hello.at("robot_model_sha256").get<std::string>().size(), 64u);
  EXPECT_EQ(hello.at("site_model_sha256").get<std::string>().size(), 64u);
  const json & config = hello.at("config");
  for (const char * key : {"medium", "medium_config", "lidar", "scan_decimation", "timeout_s", "iteration_budget", "perturb_start",
                           "stall_s"})
    EXPECT_TRUE(config.contains(key)) << key;
}

TEST(Session, MissionGoalsMergeReplansOfOneGoal)
{
  // Nav2 publishes a /plan per replan: consecutive plans to the same goal are one mission goal (its first route)
  auto goal = [](double x, std::vector<Eigen::Vector2d> pts) {
    mmm::RecordedGoal g;
    g.points = std::move(pts);
    g.goal = {x, 0.0, 0.0};
    return g;
  };
  const std::vector<Eigen::Vector2d> line{{0.0, 0.0}, {1.0, 0.0}};
  const auto goals = mmc::mission_goals({goal(1.0, line), goal(1.0, {{0.5, 0.0}, {1.0, 0.0}}), goal(2.0, line),
                                         goal(2.0, {{0.0, 0.0}}), goal(1.0, line)});
  ASSERT_EQ(goals.size(), 3u);
  EXPECT_EQ(goals[0].goal[0], 1.0);
  EXPECT_EQ(goals[0].points.front().x(), 0.0);  // the first route of the run
  EXPECT_EQ(goals[1].goal[0], 2.0);
  EXPECT_EQ(goals[2].goal[0], 1.0);
}

TEST(Session, MissionRunsItsGoalsInOrder)
{
  // two goals: the second starts where and when the first ended
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const auto & x = s.start_state();
  const Eigen::Vector2d a(x(0), x(1)), b = a + 2.0 * Eigen::Vector2d(std::cos(x(2)), std::sin(x(2)));
  const Eigen::Vector2d c = b + 1.5 * Eigen::Vector2d(std::cos(x(2)), std::sin(x(2)));
  s.set_mission({{mmm::Route({a, b}), {b.x(), b.y(), x(2)}}, {mmm::Route({b, c}), {c.x(), c.y(), x(2)}}});
  int cycles = 0;
  while (s.step_cycle() && cycles < 4000) ++cycles;
  std::vector<json> reached;
  for (const auto & e : s.take_events())
    if (e.at("event") == "goal_reached") reached.push_back(e);
  ASSERT_EQ(reached.size(), 2u);
  EXPECT_EQ(reached[0].at("goal"), 0);
  EXPECT_EQ(reached[1].at("goal"), 1);
  EXPECT_GT(reached[1].at("t").get<double>(), reached[0].at("t").get<double>());
  const json r = s.summary();
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_EQ(r.at("goals").size(), 2u);
  EXPECT_NEAR(s.plant().state()(0), c.x(), 0.15);
  EXPECT_NEAR(s.plant().state()(1), c.y(), 0.15);
}

TEST(Session, TimesOutAtTheScenariosTimeout)
{
  // Unity's runner gives each scenario its own timeout_s (store_room 300 s, low_beam_123 120 s): the replicas must too
  auto config_timeout = [](const std::string & scenario) {
    mmc::Session s(ideal());
    s.reset(scenario, "", std::nullopt, 1);
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Hello) return h.at("config").at("timeout_s").get<double>();
    }
    return -1.0;
  };
  EXPECT_EQ(config_timeout("v2_store_room_nav"), 300.0);
  EXPECT_EQ(config_timeout("v2_low_beam_123_nav"), 120.0);
  auto c = ideal();
  c.timeout_s = 5.0;  // an explicit timeout wins
  mmc::Session s(c);
  s.reset("v2_store_room_nav", "", std::nullopt, 1);
  int cycles = 0;
  while (s.step_cycle()) ++cycles;
  EXPECT_LE(cycles, 5 * 50 + 2);
}

TEST(Session, ProfilesTiming)
{
  // gate P: the plant step's wall time per cycle against the 20 ms cycle, and the scans' cast times
  auto c = ideal();
  c.profile_timing = true;
  c.lidar = true;
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 60 && s.step_cycle(); ++k) {
  }
  const json timing = s.summary().at("timing");
  EXPECT_GT(timing.at("plant_step_ms").at("p50").get<double>(), 0.0);
  EXPECT_GE(timing.at("plant_step_ms").at("p99").get<double>(), timing.at("plant_step_ms").at("p50").get<double>());
  EXPECT_GT(timing.at("plant_step_fraction_of_real_time").get<double>(), 0.0);
  EXPECT_GE(timing.at("scan_cast_ms").at("n").get<int>(), 5);
  EXPECT_GT(timing.at("scan_cast_ms").at("p99").get<double>(), 0.0);
}

TEST(Session, ProfilesB5Timing)
{
  // E2 Task 9 (T7): with profile_timing the summary also has B5's QP solve time and its cycle time without the
  // diagnostics, one sample per B5 cycle
  auto c = ideal();
  c.profile_timing = true;
  c.medium = false;
  c.diagnostics = true;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  int cycles = 0;
  for (int k = 0; k < 60 && s.step_cycle(); ++k) ++cycles;
  const json timing = s.summary().at("timing");
  const json solve = timing.at("b5_solve_ms"), cycle = timing.at("b5_cycle_ms");
  EXPECT_EQ(solve.at("n").get<int>(), cycles);
  EXPECT_EQ(cycle.at("n").get<int>(), cycles);
  EXPECT_GT(solve.at("p50").get<double>(), 0.0);
  EXPECT_GE(solve.at("p99").get<double>(), solve.at("p50").get<double>());
  EXPECT_GE(cycle.at("p50").get<double>(), solve.at("p50").get<double>()) << "a cycle includes its solve";
}

TEST(Session, TheTimingRecordHasOneB5SamplePerCycle)
{
  // Phase 6 Task 3 (design 5.7): the raw per-cycle wall times, written beside the summary and never into the log
  auto c = ideal();
  c.profile_timing = true;
  c.stop_check = true;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 3);
  s.set_goal(ahead(s));
  int cycles = 0;
  while (s.step_cycle()) ++cycles;
  const json r = s.summary(), t = s.timing_record();
  ASSERT_GT(cycles, 0);
  const json & b5 = t.at("b5");
  for (const char * key : {"linearize_s", "collision_s", "setup_s", "solve_s", "total_s", "cycle_s"})
    EXPECT_EQ(b5.at(key).size(), r.at("b5_cycles").get<size_t>()) << key;
  const auto solve = b5.at("solve_s").get<std::vector<double>>(), total = b5.at("total_s").get<std::vector<double>>(),
             cycle = b5.at("cycle_s").get<std::vector<double>>();
  ASSERT_FALSE(solve.empty());
  const auto stop = t.at("stop_check_s").get<std::vector<double>>();
  EXPECT_EQ(stop.size(), r.at("stop_check").at("checks").get<size_t>());
  const double longest = *std::max_element(stop.begin(), stop.end());
  size_t solved = 0, checked = 0;
  for (size_t i = 0; i < solve.size(); ++i) {
    solved += solve[i] > 0.0;  // a cycle without a QP (the hold at the goal) has a sample too, of 0
    EXPECT_GE(solve[i], 0.0);
    EXPECT_LE(solve[i], total[i]) << "a cycle includes its solve";
    // review I1: a cycle carries its own tick's stop check alone, never the checks of the hold before it
    EXPECT_GE(cycle[i] - total[i], 0.0);
    EXPECT_LE(cycle[i] - total[i], longest + 1e-12) << "cycle " << i << " carries more than one stop check";
    checked += cycle[i] > total[i];
  }
  EXPECT_GT(2 * solved, solve.size());
  EXPECT_GT(2 * checked, cycle.size()) << "the stop check runs in B5's ticks";
  const double extra = std::accumulate(cycle.begin(), cycle.end(), 0.0) - std::accumulate(total.begin(), total.end(), 0.0);
  EXPECT_LE(extra, std::accumulate(stop.begin(), stop.end(), 0.0) + 1e-9);
  EXPECT_EQ(t.at("f2_solve_s"), r.at("medium_solve_s"));
  EXPECT_FALSE(t.at("f2_solve_s").empty());
  EXPECT_EQ(t.at("plant_step_s").size(), r.at("timing").at("plant_step_ms").at("n").get<size_t>());
  EXPECT_TRUE(t.contains("perception_s") && t.contains("route_search_s") && t.contains("scan_cast_s") &&
              t.contains("f2_round_wall_s"));
  EXPECT_GT(t.at("process").at("cpu_user_s").get<double>(), 0.0);
  EXPECT_GE(t.at("process").at("cpu_system_s").get<double>(), 0.0);
  EXPECT_GT(t.at("process").at("peak_rss_kb").get<long>(), 0);
  EXPECT_DOUBLE_EQ(t.at("sim_time_s").get<double>(), r.at("time_s").get<double>());
  EXPECT_DOUBLE_EQ(t.at("medium_period_s").get<double>(), 0.4);
  EXPECT_DOUBLE_EQ(t.at("medium_cap_s").get<double>(), 0.28);
}

TEST(Session, TheTimingRecordIsEmptyWithoutProfileTiming)
{
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 3);
  s.set_goal(ahead(s));
  for (int k = 0; k < 20 && s.step_cycle(); ++k) {
  }
  EXPECT_TRUE(s.timing_record().empty());
}

TEST(Session, TheTimingRecordOfB5AloneHasNoMediumCap)
{
  auto c = ideal();
  c.profile_timing = true;
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 20 && s.step_cycle(); ++k) {
  }
  const json t = s.timing_record();
  EXPECT_TRUE(t.at("medium_cap_s").is_null());
  EXPECT_TRUE(t.at("medium_period_s").is_null());
  EXPECT_TRUE(t.at("f2_solve_s").empty());
  EXPECT_EQ(t.at("b5").at("total_s").size(), 20u);
}

TEST(Session, ProfileTimingLeavesTheLogAsItIs)
{
  // the timed computation is the tabled one: the same frames with and without the timing record
  std::vector<std::vector<std::string>> frames;
  for (const bool profile : {false, true}) {
    auto config = ideal();
    config.profile_timing = profile;
    config.stop_check = true;
    config.log_path = (std::filesystem::temp_directory_path() / (profile ? "test_timing_on.mmlog" : "test_timing_off.mmlog")).string();
    {
      mmc::Session s(config);
      s.reset("v2_open_yard_nav", "", std::nullopt, 3);
      s.set_goal(ahead(s));
      while (s.step_cycle()) {
      }
    }
    mmp::RunLogReader r(config.log_path);
    frames.emplace_back();
    std::string frame;
    while (r.next(frame)) frames.back().push_back(frame);
    std::filesystem::remove(config.log_path);
  }
  ASSERT_GT(frames[0].size(), 50u);
  ASSERT_EQ(frames[0].size(), frames[1].size());
  size_t different = 0;
  for (size_t i = 1; i < frames[0].size(); ++i) different += frames[0][i] != frames[1][i];  // 0: the Hello (its settings)
  EXPECT_EQ(different, 0u);
}

TEST(Session, B5TimingSampleTakesTheCycleTimeAsTheControllerReportsIt)
{
  // Task 9 review I3: CycleTiming::total_s already leaves the diagnostics out; the sample must not subtract them again
  mmm::CycleTiming tm;
  tm.solve_s = 0.001;
  tm.total_s = 0.003;
  tm.diagnostics_s = 0.002;
  const auto [solve, cycle] = mmc::b5_timing_sample(tm);
  EXPECT_EQ(solve, 0.001);
  EXPECT_EQ(cycle, 0.003);
}

TEST(Session, StateFramesCarryTheSlackGate)
{
  // diagnosing holds (gate R's store room): B5's slack gate each cycle, [gate_slack, gate_violation, unsafe]
  auto c = ideal();
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 5; ++k) s.step_cycle();
  int states = 0;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (!mmp::decode(f, type, h, b, used) || type != mmp::FrameType::State) continue;
    ++states;
    ASSERT_TRUE(h.contains("gate")) << h.dump();
    ASSERT_EQ(h.at("gate").size(), 3u);
    EXPECT_GE(h.at("gate")[0].get<double>(), 0.0);
  }
  EXPECT_EQ(states, 5);
}

TEST(Session, FailedResetKeepsThePreviousRun)
{
  // final review: a reset that throws (a V1 scenario: the plant has only the V2 site) must leave the previous run
  // whole, not a plant that was never reset (move_body on it dereferenced a null model)
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_ANY_THROW(s.reset("overhead_course_nav", "", std::nullopt, 1));
  EXPECT_NO_THROW(s.move_body("reserved/0", {-3.0, -4.0, 0.9}, 0.0));
  EXPECT_EQ(s.summary().at("cell").get<std::string>(), "v2_open_yard_nav");
  EXPECT_TRUE(s.step_cycle());
}

TEST(Session, SameSeedSameLogBytesRealisticWithLidar)
{
  // E2 in the campaigns' configuration: realistic (the wheels base), closed loop with F2, the lidar on
  auto run = [](const std::string & name) {
    const auto path = std::filesystem::temp_directory_path() / name;
    auto c = ideal();
    c.mode = mmp::PlantMode::Realistic;
    c.lidar = true;
    c.log_path = path.string();
    {
      mmc::Session s(c);
      s.reset("v2_open_yard_nav", "", std::nullopt, 6);
      s.set_goal(ahead(s));
      for (int k = 0; k < 400 && s.step_cycle(); ++k) {
      }
    }
    const std::string b = bytes_of(path);
    std::filesystem::remove(path);
    return b;
  };
  const std::string a = run("e2_real_a.mmlog"), b = run("e2_real_b.mmlog");
  ASSERT_GT(a.size(), 100000u);
  EXPECT_TRUE(a == b);
}

TEST(Session, HelloHashesTheModelTheModeBuilds)
{
  // ideal mode builds the planar robot.xml, realistic the wheels model: the Hello's hash names the one simulated
  auto hash = [](mmp::PlantMode mode) {
    auto c = ideal();
    c.mode = mode;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Hello) return h.at("robot_model_sha256").get<std::string>();
    }
    return std::string();
  };
  const std::string ideal_hash = hash(mmp::PlantMode::Ideal), realistic_hash = hash(mmp::PlantMode::Realistic);
  ASSERT_EQ(ideal_hash.size(), 64u);
  EXPECT_NE(ideal_hash, realistic_hash);
}

TEST(Session, StallEndsARunThatStopsMakingProgress)
{
  // door_105's straight start-goal line runs into the building's wall: B5 stops there; without a stall detector the run
  // waits out its 150 s timeout
  auto c = ideal();
  c.stall_s = 3.0;
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  while (s.step_cycle()) {
  }
  bool stalled = false;
  for (const auto & e : s.take_events()) stalled = stalled || e.at("event") == "stalled";
  EXPECT_TRUE(stalled);
  const json r = s.summary();
  EXPECT_FALSE(r.at("reached").get<bool>());
  EXPECT_TRUE(r.at("stalled").get<bool>());
  EXPECT_FALSE(r.at("timed_out").get<bool>());
  EXPECT_LT(r.at("time_s").get<double>(), 60.0);
}

TEST(Session, StallDetectorLeavesAMovingRunAlone)
{
  auto c = ideal();
  c.stall_s = 3.0;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  while (s.step_cycle()) {
  }
  const json r = s.summary();
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_FALSE(r.at("stalled").get<bool>());
}

TEST(Session, ReachedAfterClickedGoals)
{
  // a goal clicked after a reached one: the summary covers the goals set last
  mmc::Session s(ideal());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  while (s.step_cycle()) {
  }
  const auto x = s.plant().state();
  s.set_goal({x(0) + 1.0 * std::cos(x(2)), x(1) + 1.0 * std::sin(x(2)), x(2)});
  while (s.step_cycle()) {
  }
  EXPECT_TRUE(s.summary().at("reached").get<bool>());
}

TEST(Session, SummaryTimeIsTheGoalsTime)
{
  auto c = ideal();
  c.timeout_s = 1.0;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  while (s.step_cycle()) {
  }
  const json r = s.summary();
  EXPECT_DOUBLE_EQ(r.at("time_s").get<double>(), r.at("goals").back().at("time_s").get<double>());
}

TEST(Session, CellNamesTheCorpusCell)
{
  auto c = ideal();
  c.cell = "v2_door_105_nav@20261101T163932Z";
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_EQ(s.summary().at("cell").get<std::string>(), "v2_door_105_nav@20261101T163932Z");
}

// ---- E1 (spec 2026-11-08 Section 3.2-3.3): the decision trace, the B5 config variant and the start nudge ----
namespace
{
std::vector<std::pair<mmp::FrameType, json>> headers(mmc::Session & s)
{
  std::vector<std::pair<mmp::FrameType, json>> out;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used)) out.emplace_back(type, h);
  }
  return out;
}

json hello_of(mmc::Session & s)
{
  for (const auto & [type, h] : headers(s))
    if (type == mmp::FrameType::Hello) return h;
  return json();
}

std::string shipped_b5_yaml()
{
  return ament_index_cpp::get_package_share_directory("mobile_manipulator_mpc") + "/config/wholebody_mpc.yaml";
}

// a copy of the shipped B5 config with its slack_gate_inside line replaced by `rule`
std::string b5_variant(const std::string & name, const std::string & rule)
{
  std::ifstream in(shipped_b5_yaml());
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream out(path);
  for (std::string line; std::getline(in, line);)
    out << (line.rfind("slack_gate_inside:", 0) == 0 ? "slack_gate_inside: " + rule : line) << "\n";
  return path.string();
}
}  // namespace

TEST(Session, StateFramesCarryTheDwell)
{
  auto c = ideal();
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 5; ++k) s.step_cycle();
  int states = 0;
  for (const auto & [type, h] : headers(s)) {
    if (type != mmp::FrameType::State) continue;
    ++states;
    ASSERT_TRUE(h.contains("dwell")) << h.dump();
    const int dwell = h.at("dwell").get<int>();
    EXPECT_TRUE(dwell == 0 || dwell == 1);
    if (dwell == 1) EXPECT_EQ(h.at("status"), "holding");
  }
  EXPECT_EQ(states, 5);
}

TEST(Session, PlansFramesCarryTheDecision)
{
  mmc::Session s(ideal());  // the medium layer on
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 60; ++k) s.step_cycle();
  int plans = 0;
  for (const auto & [type, h] : headers(s)) {
    if (type != mmp::FrameType::Plans) continue;
    ++plans;
    for (const char * key : {"seed", "full_multistart", "waiting", "homotopy_switched", "seeds"})
      ASSERT_TRUE(h.contains(key)) << key << " in " << h.dump();
    ASSERT_FALSE(h.at("seeds").empty());
    bool winner_listed = false;
    for (const auto & row : h.at("seeds")) {
      ASSERT_EQ(row.size(), 5u) << row.dump();  // name, merit, feasible 0/1, progress_m, merged 0/1 (CP1)
      EXPECT_TRUE(row[2] == 0 || row[2] == 1);
      EXPECT_TRUE(row[4] == 0 || row[4] == 1);
      winner_listed = winner_listed || row[0] == h.at("seed");
    }
    if (h.at("status") != "stale_reused") EXPECT_TRUE(winner_listed) << h.dump();  // stale: the reused plan's winner
  }
  EXPECT_GT(plans, 0);
}

TEST(Session, StartNudgeMovesOnlyTheYaw)
{
  mmc::Session plain(ideal());
  plain.reset("v2_open_yard_nav", "", std::nullopt, 5);
  auto c = ideal();
  c.start_nudge_rad = 1e-12;
  mmc::Session nudged(c);
  nudged.reset("v2_open_yard_nav", "", std::nullopt, 5);
  const auto a = plain.start_state(), b = nudged.start_state();
  for (int i = 0; i < a.size(); ++i)
    if (i != 2) EXPECT_EQ(a(i), b(i)) << i;
  EXPECT_NEAR(b(2) - a(2), 1e-12, 1e-15);
  EXPECT_EQ(plain.summary().at("start_nudge_rad").get<double>(), 0.0);
  EXPECT_EQ(nudged.summary().at("start_nudge_rad").get<double>(), 1e-12);
  EXPECT_EQ(hello_of(nudged).at("config").at("start_nudge_rad").get<double>(), 1e-12);
}

TEST(Session, DiagnosticsAddTheGateDepthTraceWithoutChangingTheRun)
{
  // E1 Task 9: with diagnostics the State frames carry diag = [deepest pair's depth m, its stage-1 prediction m,
  // the plan's linearization error m or null]; the run itself (state blocks, outcome) is unchanged
  auto run = [](bool diagnostics) {
    auto c = ideal();
    c.medium = false;
    c.diagnostics = diagnostics;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 2);
    s.set_goal(ahead(s));
    for (int k = 0; k < 40; ++k) s.step_cycle();
    std::vector<std::vector<float>> poses;
    int with_diag = 0;
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (!mmp::decode(f, type, h, b, used) || type != mmp::FrameType::State) continue;
      poses.push_back(b.at(0));
      if (h.contains("diag")) {
        ++with_diag;
        EXPECT_EQ(h.at("diag").size(), 3u) << h.dump();
      }
    }
    return std::make_pair(poses, with_diag);
  };
  const auto plain = run(false), diag = run(true);
  EXPECT_EQ(plain.second, 0);
  EXPECT_EQ(diag.second, 40);
  EXPECT_EQ(plain.first, diag.first) << "diagnostics changed the run";
}

TEST(Session, DiagnosticsCarryPairGradientAndCommand)
{
  // E2 Task 1: under diagnostics every State frame also carries diag_pair (the deepest gated pair, empty without one),
  // diag_grad (its distance gradient, 9) and diag_cmd (the command B5 sent this cycle, 8); without diagnostics none
  auto run = [](bool diagnostics) {
    auto c = ideal();
    c.medium = false;
    c.diagnostics = diagnostics;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 2);
    s.set_goal(ahead(s));
    for (int k = 0; k < 40; ++k) s.step_cycle();
    std::vector<std::pair<json, std::vector<std::vector<float>>>> states;
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::State) states.emplace_back(h, b);
    }
    return states;
  };
  const auto plain = run(false), diag = run(true);
  ASSERT_EQ(plain.size(), 40u);
  ASSERT_EQ(diag.size(), 40u);
  for (const auto & [h, b] : plain)
    for (const char * key : {"diag_pair", "diag_grad", "diag_kink", "diag_cmd", "diag_plan_u0", "diag_nearest"})
      EXPECT_FALSE(h.contains(key)) << key;
  int moving = 0, arm_moving = 0;
  for (const auto & [h, b] : diag) {
    ASSERT_TRUE(h.contains("diag_cmd") && h.contains("diag_grad") && h.contains("diag_pair")) << h.dump();
    ASSERT_EQ(h.at("diag_cmd").size(), 8u);
    ASSERT_EQ(h.at("diag_grad").size(), 9u);
    ASSERT_EQ(h.at("diag_kink").size(), 9u);
    // E2 Task 4b: [link, obstacle, distance, in stage 1 0/1, in any row 0/1, rows dropped]
    ASSERT_TRUE(h.contains("diag_nearest")) << h.dump();
    ASSERT_EQ(h.at("diag_nearest").size(), 6u);
    const bool deep = h.at("diag").at(0).get<double>() > 0.0;
    EXPECT_EQ(deep, !h.at("diag_pair").get<std::string>().empty()) << h.dump();
    // the ideal plant executes the base command as sent (zero while static friction holds it)
    const double v = h.at("diag_cmd").at(0).get<double>(), w = h.at("diag_cmd").at(1).get<double>();
    const double ev = b.at(2).at(0), ew = b.at(2).at(1);
    if (ev != 0.0 || ew != 0.0) {
      ++moving;
      EXPECT_NEAR(ev, v, 1e-6);
      EXPECT_NEAR(ew, w, 1e-6);
    }
    // and the arm's joint velocities as sent (Task 1 response check: all six entries, not only the base)
    for (size_t i = 2; i < 8; ++i) {
      const double requested = h.at("diag_cmd").at(i).get<double>(), executed = b.at(2).at(i);
      EXPECT_NEAR(executed, requested, 1e-7 + 1e-6 * std::abs(requested)) << "joint " << i - 2;
      arm_moving += std::abs(executed) > 1e-6;
    }
  }
  EXPECT_GT(moving, 10) << "the base never moved: the command check saw nothing";
  EXPECT_GT(arm_moving, 10) << "the arm never moved: the arm entries were not checked";
}

namespace
{
// The State frames of a diagnostics run: (header, blocks), in order.
std::vector<std::pair<json, std::vector<std::vector<float>>>> diagnostic_states(mmp::PlantMode mode, int cycles)
{
  auto c = ideal();
  c.medium = false;
  c.mode = mode;
  c.diagnostics = true;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 2);
  s.set_goal(ahead(s));
  for (int k = 0; k < cycles && s.step_cycle(); ++k) {
  }
  std::vector<std::pair<json, std::vector<std::vector<float>>>> states;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::State) states.emplace_back(h, b);
  }
  return states;
}
}  // namespace

TEST(Session, DiagnosticCommandDrivesTheTransitionIntoItsFrame)
{
  // E2 Task 1 review F2: a State frame at t carries the command sent at t - 0.02 (and the gate's pair and gradient
  // evaluated then): the transition from record j-1's pose to record j's uses record j's diag_cmd. On the ideal plant
  // (B5's own model, executed as sent) that replay is exact up to the float32 pose blocks; the start frame's command
  // is a cycle off and is not.
  const auto states = diagnostic_states(mmp::PlantMode::Ideal, 60);
  ASSERT_EQ(states.size(), 60u);
  auto pose = [&](size_t j) {
    mmm::State x;
    for (int i = 0; i < 9; ++i) x(i) = states[j].second.at(0).at(static_cast<size_t>(i));
    return x;
  };
  auto cmd = [&](size_t j) {
    mmm::Control u;
    for (int i = 0; i < 8; ++i) u(i) = states[j].first.at("diag_cmd").at(static_cast<size_t>(i)).get<double>();
    return u;
  };
  double ending = 0.0, starting = 0.0;
  for (size_t j = 1; j < states.size(); ++j) {
    const double dt = states[j].first.at("t").get<double>() - states[j - 1].first.at("t").get<double>();
    ASSERT_NEAR(dt, 0.02, 1e-9);
    ending = std::max(ending, (mmm::discrete_step(pose(j - 1), cmd(j), dt).x_next - pose(j)).head<3>().cwiseAbs().maxCoeff());
    starting =
      std::max(starting, (mmm::discrete_step(pose(j - 1), cmd(j - 1), dt).x_next - pose(j)).head<3>().cwiseAbs().maxCoeff());
  }
  EXPECT_LT(ending, 2e-6);
  EXPECT_GT(starting, 2e-5) << "the speed changes along the run, so a cycle's offset shows";
}

TEST(Session, DiagnosticCommandIsTheRequestedControlNotTheExecutedOne)
{
  // E2 Task 1 review F1: diag_cmd is the control B5 requested (what B5's model assumes; the identified delay and lag
  // are the whole command pipeline's). In realistic mode the base lags its command and the arm follows the trajectory
  // built from the plan (the executed block's last six), so the executed block is not the command.
  const auto states = diagnostic_states(mmp::PlantMode::Realistic, 150);
  ASSERT_GT(states.size(), 100u);
  double base = 0.0, arm = 0.0;
  for (const auto & [h, b] : states) {
    for (size_t i = 0; i < 2; ++i) base = std::max(base, std::abs(h.at("diag_cmd").at(i).get<double>() - b.at(2).at(i)));
    for (size_t i = 2; i < 8; ++i) arm = std::max(arm, std::abs(h.at("diag_cmd").at(i).get<double>() - b.at(2).at(i)));
  }
  EXPECT_GT(base, 1e-3) << "the realistic base never lagged its logged command: is diag_cmd the executed twist?";
  EXPECT_GT(arm, 0.0) << "the requested arm velocity equals the trajectory's in every frame: is diag_cmd the reference?";
}

TEST(Session, DiagnosticsCarryThePlansFirstControl)
{
  // E2 Task 4: diag_plan_u0 is the control B5's plan asked for before the output stage (the rate band around the last
  // command, the boxes and the breakaway boost from rest), so the measurement can tell what the plan predicted from
  // what was sent. Starting from rest the boost raises a planned creep to the breakaway: the two differ there.
  const auto states = diagnostic_states(mmp::PlantMode::Ideal, 60);
  ASSERT_EQ(states.size(), 60u);
  int differ = 0, equal = 0;
  for (const auto & [h, b] : states) {
    ASSERT_TRUE(h.contains("diag_plan_u0")) << h.dump();
    ASSERT_EQ(h.at("diag_plan_u0").size(), 8u);
    double gap = 0.0;
    for (size_t i = 0; i < 8; ++i)
      gap = std::max(gap, std::abs(h.at("diag_plan_u0").at(i).get<double>() - h.at("diag_cmd").at(i).get<double>()));
    (gap > 1e-6 ? differ : equal) += 1;
  }
  EXPECT_GT(differ, 0) << "the output stage never changed the plan's control: is diag_plan_u0 the command?";
  EXPECT_GT(equal, 0) << "the plan's control never went out unchanged: is diag_plan_u0 the plan's?";
}

TEST(Session, TheDepthGuardIsTracedWhenOn)
{
  // E1 CP3: State frames carry guard = [held 0/1, deepest measured depth] when the B5 config turns the guard on
  auto guard_frames = [](const std::string & config) {
    auto c = ideal();
    c.medium = false;
    c.b5_config = config;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    s.set_goal(ahead(s));
    for (int k = 0; k < 5; ++k) s.step_cycle();
    int n = 0;
    for (const auto & [type, h] : headers(s))
      if (type == mmp::FrameType::State && h.contains("guard")) {
        ++n;
        EXPECT_EQ(h.at("guard").size(), 2u);
      }
    return n;
  };
  const auto on = std::filesystem::temp_directory_path() / "e1_b5_guard.yaml";
  {
    std::ifstream in(shipped_b5_yaml());
    std::ofstream out(on);
    for (std::string line; std::getline(in, line);)
      out << (line.rfind("slack_gate_depth_guard_m:", 0) == 0 ? "slack_gate_depth_guard_m: 0.002" : line) << "\n";
  }
  EXPECT_EQ(guard_frames(""), 0);
  EXPECT_EQ(guard_frames(on.string()), 5);
}

TEST(Session, B5ConfigVariantIsLoadedAndHashed)
{
  mmc::Session shipped(ideal());
  shipped.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json base = hello_of(shipped).at("config");
  EXPECT_EQ(base.at("gate_rule"), "absolute");  // the shipped default since E1 (2026-11-09)
  EXPECT_EQ(base.at("b5_config_sha256").get<std::string>().size(), 64u);
  auto c = ideal();
  c.b5_config = b5_variant("e1_b5_increment.yaml", "increment");  // the frozen rule as a variant
  mmc::Session variant(c);
  variant.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json v = hello_of(variant).at("config");
  EXPECT_EQ(v.at("gate_rule"), "increment");
  EXPECT_EQ(v.at("b5_config"), c.b5_config);
  EXPECT_NE(v.at("b5_config_sha256"), base.at("b5_config_sha256"));
  EXPECT_EQ(variant.summary().at("gate_rule"), "increment");
  EXPECT_EQ(variant.summary().at("b5_config_sha256"), v.at("b5_config_sha256"));
  // the same bytes, the same hash
  c.b5_config = b5_variant("e1_b5_absolute.yaml", "absolute");
  mmc::Session copy(c);
  copy.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_EQ(hello_of(copy).at("config").at("b5_config_sha256"), base.at("b5_config_sha256"));
}

namespace
{
std::string mujoco_tracking_yaml()
{
  return ament_index_cpp::get_package_share_directory("mobile_manipulator_mpc") + "/config/tracking_model_mujoco.yaml";
}
}  // namespace

TEST(Session, DefaultTrackingModelIsTheMujocoOne)
{
  // E2 Task 11 (CP4, user 2026-11-14): a plant run whose B5 config names no tracking model predicts with the installed
  // MuJoCo model and corrects its turn gain alone; "none" is the unicycle; a config that names a model keeps it and
  // its own correction; --tracking-adaptation still overrides
  mmc::Session plain(ideal());
  plain.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json d = hello_of(plain).at("config");
  EXPECT_EQ(d.at("tracking_model"), mujoco_tracking_yaml());
  EXPECT_EQ(d.at("tracking_model_sha256").get<std::string>().size(), 64u);
  EXPECT_EQ(d.at("tracking_adaptation"), true);
  EXPECT_EQ(d.at("tracking_adapt_sideslip"), false);
  auto c = ideal();
  c.tracking_model = "none";
  mmc::Session unicycle(c);
  unicycle.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json u = hello_of(unicycle).at("config");
  EXPECT_EQ(u.at("tracking_model"), "");
  EXPECT_EQ(u.at("tracking_adaptation"), false);
  c = ideal();
  c.tracking_adaptation = 0;
  mmc::Session fixed(c);
  fixed.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json f = hello_of(fixed).at("config");
  EXPECT_EQ(f.at("tracking_model"), mujoco_tracking_yaml());
  EXPECT_EQ(f.at("tracking_adaptation"), false);
  // a B5 config naming its own model (and no correction) keeps both
  std::ifstream in(shipped_b5_yaml());
  const auto own = std::filesystem::temp_directory_path() / "e2_own_tracking_model.yaml";
  {
    std::ofstream out(own);
    for (std::string line; std::getline(in, line);)
      out << (line.rfind("tracking_model:", 0) == 0 ? "tracking_model: " + mujoco_tracking_yaml() : line) << "\n";
  }
  c = ideal();
  c.b5_config = own.string();
  mmc::Session configured(c);
  configured.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json o = hello_of(configured).at("config");
  EXPECT_EQ(o.at("tracking_model"), mujoco_tracking_yaml());
  EXPECT_EQ(o.at("tracking_adaptation"), false);  // the config's, not the default's (on)
}

TEST(Session, ConfigTrackingModelReadsEveryYamlSpelling)
{
  // final review C3: whether a B5 config names a tracking model comes from B5's own loader (the scripts ask
  // plant_campaign --print-config-tracking-model), so every YAML spelling counts, and an empty value is none
  const std::string m = mujoco_tracking_yaml();
  const std::pair<std::string, std::string> cases[] = {
    {"tracking_model: \"" + m + "\"", m}, {"tracking_model: '" + m + "'", m}, {"\"tracking_model\": " + m, m},
    {"tracking_model: " + m + "  # a comment", m}, {"tracking_model: ''", ""}, {"tracking_model: \"\"", ""}};
  int n = 0;
  for (const auto & [line, expected] : cases) {
    std::ifstream in(shipped_b5_yaml());
    const auto path = std::filesystem::temp_directory_path() / ("e2_spelling_" + std::to_string(n++) + ".yaml");
    {
      std::ofstream out(path);
      for (std::string l; std::getline(in, l);) out << (l.rfind("tracking_model:", 0) == 0 ? line : l) << "\n";
    }
    EXPECT_EQ(mmc::config_tracking_model(path.string()), expected) << line;
  }
  EXPECT_EQ(mmc::config_tracking_model(""), "");  // the installed config names none
}

TEST(Session, NoneIsTheUnicycleEvenUnderAnAdaptiveConfig)
{
  // final review C2: "none" is the unicycle, so it turns off a correction the B5 config enables (else the estimator
  // would learn a turn map onto the identity prior); asking for a correction with "none" is refused
  std::ifstream in(shipped_b5_yaml());
  const auto adaptive = std::filesystem::temp_directory_path() / "e2_adaptive_tracking.yaml";
  {
    std::ofstream out(adaptive);
    for (std::string line; std::getline(in, line);) {
      if (line.rfind("tracking_model:", 0) == 0) line = "tracking_model: " + mujoco_tracking_yaml();
      if (line.rfind("tracking_adaptation:", 0) == 0) line = "tracking_adaptation: true";
      out << line << "\n";
    }
  }
  auto c = ideal();
  c.b5_config = adaptive.string();
  c.tracking_model = "none";
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json h = hello_of(s).at("config");
  EXPECT_EQ(h.at("tracking_model"), "");
  EXPECT_EQ(h.at("tracking_adaptation"), false);
  for (int adaptation : {1, 2}) {
    c.tracking_adaptation = adaptation;
    mmc::Session contradictory(c);
    EXPECT_THROW(contradictory.reset("v2_open_yard_nav", "", std::nullopt, 1), std::invalid_argument) << adaptation;
  }
  c.tracking_adaptation = 0;  // off with none: consistent
  mmc::Session off(c);
  EXPECT_NO_THROW(off.reset("v2_open_yard_nav", "", std::nullopt, 1));
}

TEST(Session, HelloRecordsTheTrackingModel)
{
  // E2 Task 7: the hello and the summary say which tracking model B5 predicted with (its path and hash; "" the
  // identity) and whether the online correction ran. --tracking-model overrides the B5 config's; "none" the identity
  // (pinned here since the MuJoCo model became the plant runs' default, Task 11).
  auto none = ideal();
  none.tracking_model = "none";
  mmc::Session shipped(none);
  shipped.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json base = hello_of(shipped).at("config");
  EXPECT_EQ(base.at("tracking_model"), "");
  EXPECT_EQ(base.at("tracking_model_sha256"), "");
  EXPECT_EQ(base.at("tracking_adaptation"), false);
  EXPECT_EQ(base.at("tracking_adapt_sideslip"), false);  // recorded; the shipped config's (false since CP4)
  auto c = ideal();
  c.tracking_model = mujoco_tracking_yaml();
  c.tracking_adaptation = 1;
  mmc::Session modelled(c);
  modelled.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json m = hello_of(modelled).at("config");
  EXPECT_EQ(m.at("tracking_model"), c.tracking_model);
  EXPECT_EQ(m.at("tracking_model_sha256").get<std::string>().size(), 64u);
  EXPECT_EQ(m.at("tracking_adaptation"), true);
  EXPECT_EQ(modelled.summary().at("tracking_model_sha256"), m.at("tracking_model_sha256"));
  EXPECT_EQ(modelled.summary().at("tracking_adaptation"), true);
  EXPECT_EQ(modelled.summary().at("tracking_adapt_sideslip"), false);  // the shipped config's
  c.tracking_adaptation = 2;  // Task 10c: --tracking-adaptation gain, the turn gain alone
  mmc::Session gain(c);
  gain.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const json g = hello_of(gain).at("config");  // the hello is read once: the session's frames are drained
  EXPECT_EQ(g.at("tracking_adaptation"), true);
  EXPECT_EQ(g.at("tracking_adapt_sideslip"), false);
  c.tracking_model = "none";
  c.tracking_adaptation = -1;
  mmc::Session identity(c);
  identity.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_EQ(hello_of(identity).at("config").at("tracking_model"), "");
  c.tracking_model = (std::filesystem::temp_directory_path() / "e2_no_such_tracking_model.yaml").string();
  mmc::Session missing(c);
  EXPECT_ANY_THROW(missing.reset("v2_open_yard_nav", "", std::nullopt, 1));
}

TEST(Session, DiagnosticsCarryTheTrackingEstimate)
{
  // E2 Task 7: under diagnostics every State frame carries diag_track = [g_inf, g_0, sideslip k], the tracking model
  // the cycle planned with: the identity's [1, 1, 0] with "none" (the default before Task 11), the file's numbers with
  // the model and no correction
  auto tracks = [](const std::string & model) {
    auto c = ideal();
    c.medium = false;
    c.diagnostics = true;
    c.tracking_model = model;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 2);
    s.set_goal(ahead(s));
    for (int k = 0; k < 20; ++k) s.step_cycle();
    std::vector<std::vector<double>> out;
    for (const auto & [type, h] : headers(s))
      if (type == mmp::FrameType::State) {
        EXPECT_TRUE(h.contains("diag_track")) << h.dump();
        if (h.contains("diag_track")) out.push_back(h.at("diag_track").get<std::vector<double>>());
      }
    return out;
  };
  const auto identity = tracks("none");
  ASSERT_EQ(identity.size(), 20u);
  for (const auto & t : identity) EXPECT_EQ(t, (std::vector<double>{1.0, 1.0, 0.0}));
  const auto modelled = tracks(mujoco_tracking_yaml());
  ASSERT_EQ(modelled.size(), 20u);
  const auto file = mmm::load_tracking_model(mujoco_tracking_yaml());
  for (const auto & t : modelled) {
    ASSERT_EQ(t.size(), 3u);
    EXPECT_DOUBLE_EQ(t[0], 1.0 + file.turn_delta_inf);
    EXPECT_DOUBLE_EQ(t[1], 1.0 + file.turn_delta_zero);
    EXPECT_DOUBLE_EQ(t[2], file.sideslip);
  }
}

namespace
{
// 40 cycles at door_105 without the medium: plain (diagnostics on), traced at B5's default stages, or at every stage
std::vector<std::tuple<mmp::FrameType, json, std::vector<std::vector<float>>>> row_trace_frames(bool trace,
                                                                                                bool all_stages)
{
  auto c = ideal();
  c.medium = false;
  c.row_trace = trace && !all_stages;  // the review-fixes switch alone: it turns the trace on itself
  c.row_trace_all_stages = trace && all_stages;
  c.diagnostics = !trace;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 40; ++k) s.step_cycle();
  std::vector<std::tuple<mmp::FrameType, json, std::vector<std::vector<float>>>> frames;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used)) frames.emplace_back(type, h, b);
  }
  return frames;
}

// The traced run against the plain one: every frame equal once the trace's keys are taken out. `stages`: the Hello's
// row_trace_stages and the traced states per frame; `controls`: the traced controls per frame. Returns the stages seen.
std::set<int> expect_trace_only(bool all_stages, const std::vector<int> & stages, size_t controls)
{
  auto plain = row_trace_frames(false, false), traced = row_trace_frames(true, all_stages);
  std::set<int> seen;
  EXPECT_EQ(plain.size(), traced.size());
  if (plain.size() != traced.size()) return seen;
  int with_rows = 0, rows_total = 0, state_index = 0;
  for (size_t i = 0; i < traced.size(); ++i) {
    json & h = std::get<1>(traced[i]);
    json & p = std::get<1>(plain[i]);
    EXPECT_EQ(std::get<0>(traced[i]), std::get<0>(plain[i])) << "frame " << i;
    if (h.contains("config")) {  // Hello
      EXPECT_DOUBLE_EQ(h.at("config").at("row_trace").get<double>(), 0.1);
      EXPECT_DOUBLE_EQ(h.at("config").at("row_trace_stage_s").get<double>(), 0.1);
      EXPECT_EQ(h.at("config").at("row_trace_stages").get<std::vector<int>>(), stages);
      EXPECT_TRUE(h.at("config").at("diagnostics").get<bool>());
      EXPECT_FALSE(p.at("config").contains("row_trace")) << "review M1: no trace key without the trace";
      EXPECT_FALSE(p.at("config").contains("row_trace_stage_s"));
      EXPECT_FALSE(p.at("config").contains("row_trace_stages"));
      h.at("config").erase("row_trace");
      h.at("config").erase("row_trace_stage_s");
      h.at("config").erase("row_trace_stages");
    }
    if (h.contains("rows_x")) {
      ++with_rows;
      EXPECT_EQ(state_index % 5, 0) << "a traced frame off the period";
      EXPECT_EQ(h.at("rows_x").size(), stages.size() * 9u);
      EXPECT_EQ(h.at("rows_u").size(), controls * 8u);
      for (const json & r : h.at("rows")) {
        EXPECT_EQ(r.size(), 15u) << r.dump();
        EXPECT_EQ(r.at(0).get<std::string>().size() > 0, true);
        const std::string type = r.at(1).get<std::string>();
        EXPECT_TRUE(type == "arm" || type == "panel" || type == "base" || type == "self" || type == "floor") << type;
        const int stage = r.at(2).get<int>();
        EXPECT_TRUE(std::find(stages.begin(), stages.end(), stage) != stages.end()) << "stage " << stage;
        seen.insert(stage);
        ++rows_total;
      }
      h.erase("rows");
      h.erase("rows_x");
      h.erase("rows_u");
    }
    if (std::get<0>(traced[i]) == mmp::FrameType::State) {
      EXPECT_TRUE(h.contains("diag_cmd") && h.contains("diag_track")) << "review I1: the analysis' inputs";
      ++state_index;
    }
    EXPECT_EQ(h, p) << "frame " << i;
    EXPECT_EQ(std::get<2>(traced[i]), std::get<2>(plain[i])) << "frame " << i;
  }
  EXPECT_EQ(with_rows, 8) << "40 cycles at a period of 5";
  EXPECT_GT(rows_total, 0) << "no row traced at door_105's start: the case does not test the encoding";
  return seen;
}
}  // namespace

TEST(Session, RowTraceLeavesOtherFramesIdentical)
{
  // E3 Task 1: with row_trace one State frame per 0.1 s (every fifth at 50 Hz) carries rows (one
  // [pair, type, stage, margin, d_lin, d_plan, g0..g8] per traced row), rows_x (the plan at stages 1, 2, 5, 10) and
  // rows_u (its controls at stages 0..9); Hello's config names the period, B5's stage and the traced stages. The trace
  // turns the diagnostics on (review I1: its analysis reads diag_cmd): against a diagnostics run every other part of
  // every frame is unchanged.
  expect_trace_only(false, {1, 2, 5, 10}, 10);
}

TEST(Session, RowTraceAtEveryStageLeavesOtherFramesIdentical)
{
  // Review-fixes mouth investigation: row_trace_all_stages (plant_campaign --row-trace-all) traces every stage of B5's
  // 20-stage horizon and its 20 controls, and changes nothing else
  std::vector<int> every(20);
  std::iota(every.begin(), every.end(), 1);
  const std::set<int> seen = expect_trace_only(true, every, 20);
  EXPECT_EQ(seen.size(), 20u) << "a stage without a traced row (the floor and self rows exist at every stage)";
}

// E3 Task 3: the tightness cells' routes (their obstacles: test_scenario_setup.cpp E3Cells)
TEST(E3Cells, TurnCellsFollowTheirOwnRoute)
{
  // a straight cell: the line from its start to its goal; a turn cell: the scenario's route, 2.5 m east, a quarter
  // turn of radius 1 m, then north, the obstacle's centre 0.5 m after the turn's end
  const mmc::ClosedLoopCase straight = mmc::make_case("e3_beam_straight_1", "");
  EXPECT_EQ(straight.route.points().size(), 2u);
  EXPECT_NEAR(straight.route.length(), 9.0, 1e-9);
  for (const std::string name : {"e3_beam_turn_1", "e3_gap_turn_4"}) {
    const mmc::ClosedLoopCase turn = mmc::make_case(name, "");
    const auto & p = turn.route.points();
    ASSERT_EQ(p.size(), 9u) << name;
    EXPECT_NEAR((p.front() - Eigen::Vector2d(-5.0, -8.0)).norm(), 0.0, 1e-6);
    EXPECT_NEAR((p.back() - Eigen::Vector2d(-1.5, -3.5)).norm(), 0.0, 1e-6);
    EXPECT_NEAR((p[7] - Eigen::Vector2d(-1.5, -7.0)).norm(), 0.0, 1e-3) << "the turn ends heading north at y -7.0";
    EXPECT_NEAR(-6.5 - p[7].y(), 0.5, 1e-3) << "the obstacle (y -6.5) is 0.5 m after the turn";
    EXPECT_NEAR(turn.route.length(), 2.5 + 1.5708 + 3.5, 0.01) << name;  // the polyline's chords are 0.005 m short
    EXPECT_NEAR(turn.goal[2], 1.570796, 1e-6);
    EXPECT_NEAR(turn.start(2), 0.0, 1e-9);
  }
}

TEST(Session, AnExplicitMediumConfigIsFingerprinted)
{
  // E3 final review I2: an explicit medium config's bytes are recorded (Hello config and summary), so a resume can tell
  // an edited file from the one a run used; the default (installed medium.yaml) keeps the Hello it had.
  const std::string installed =
    ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml";
  std::ifstream in(installed);
  std::stringstream text;
  text << in.rdbuf();
  const std::string a = ::testing::TempDir() + "e3_medium_a.yaml", b = ::testing::TempDir() + "e3_medium_b.yaml";
  std::ofstream(a) << text.str();
  std::ofstream(b) << text.str() << "\n# edited\n";
  auto hello_and_summary = [](const std::string & medium_config) {
    auto c = ideal();
    c.medium_config = medium_config;
    c.queue_frames = true;
    mmc::Session s(c);
    s.reset("v2_door_105_nav", "", std::nullopt, 1);
    json hello;
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> blocks;
      size_t used = 0;
      if (mmp::decode(f, type, h, blocks, used) && type == mmp::FrameType::Hello) hello = h;
    }
    return std::make_pair(hello, s.summary());
  };
  const auto [hello_a, summary_a] = hello_and_summary(a);
  const auto [hello_b, summary_b] = hello_and_summary(b);
  const auto [hello_default, summary_default] = hello_and_summary("");
  const std::string sha_a = hello_a.at("config").at("medium_config_sha256");
  EXPECT_EQ(sha_a.size(), 64u);
  EXPECT_EQ(summary_a.at("medium_config_sha256"), sha_a);
  EXPECT_NE(hello_b.at("config").at("medium_config_sha256"), sha_a);
  EXPECT_FALSE(hello_default.at("config").contains("medium_config_sha256"));
  EXPECT_FALSE(summary_default.contains("medium_config_sha256"));
}

// Spec 4B-2 Task 1: the viewer's new data (stream-protocol.md, Prediction; Plans block 1; Scan block 2)
namespace
{
struct Decoded
{
  mmp::FrameType type{};
  json header;
  std::vector<std::vector<float>> blocks;
};
std::string capabilities(const std::vector<Decoded> & frames)
{
  for (const auto & d : frames)
    if (d.type == mmp::FrameType::Hello && d.header.contains("capabilities")) return d.header.at("capabilities").dump();
  return "";
}
std::vector<Decoded> decoded(mmc::Session & s)
{
  std::vector<Decoded> out;
  for (const auto & f : s.take_frames()) {
    Decoded d;
    size_t used = 0;
    if (mmp::decode(f, d.type, d.header, d.blocks, used)) out.push_back(std::move(d));
  }
  return out;
}
}  // namespace

TEST(Session, PredictionFrameLayoutAndRate)
{
  auto c = ideal();
  c.prediction = true;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 50; ++k) s.step_cycle();
  int predictions = 0, states = 0;
  const auto frames = decoded(s);
  for (const auto & d : frames) {
    if (d.type == mmp::FrameType::State) ++states;
    if (d.type != mmp::FrameType::Prediction) continue;
    ++predictions;
    EXPECT_DOUBLE_EQ(d.header.at("stage_dt").get<double>(), 0.1);
    const int stages = d.header.at("stages").get<int>();
    EXPECT_EQ(stages, 20);
    ASSERT_EQ(d.blocks.size(), 1u);
    EXPECT_EQ(d.blocks[0].size(), static_cast<size_t>((stages + 1) * 9));
    for (const char * key : {"t", "status", "plan_id"}) EXPECT_TRUE(d.header.contains(key)) << key;
  }
  EXPECT_EQ(states, 50);
  EXPECT_EQ(predictions, 10) << "every fifth B5 cycle";
  EXPECT_NE(capabilities(frames).find("b5_prediction"), std::string::npos);
}

TEST(Session, PredictionDoesNotChangeTheRun)
{
  auto run = [](bool prediction) {
    auto c = ideal();
    c.prediction = prediction;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 2);
    s.set_goal(ahead(s));
    for (int k = 0; k < 60; ++k) s.step_cycle();
    std::vector<std::vector<float>> states;
    for (const auto & d : decoded(s))
      if (d.type == mmp::FrameType::State) states.push_back(d.blocks.at(0));
    return states;
  };
  EXPECT_EQ(run(false), run(true)) << "the prediction changed the run";
}

TEST(Session, DisplaySamplesMatchThePlanSamples)
{
  mmc::Session s(ideal());  // the medium layer on
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 60; ++k) s.step_cycle();
  int checked = 0;
  const auto frames = decoded(s);
  for (const auto & d : frames) {
    if (d.type != mmp::FrameType::Plans || d.header.at("status") == "stale_reused") continue;
    ASSERT_GE(d.blocks.size(), 2u) << "block 1: the display samples";
    const auto & display = d.blocks[1];
    ASSERT_EQ(display.size() % 10, 0u);
    const size_t n = display.size() / 10;
    ASSERT_GE(n, 2u);
    for (size_t i = 0; i < n; ++i) EXPECT_NEAR(display[i * 10], 0.1 * static_cast<double>(i), 1e-5);
    for (int k = 0; k < 9; ++k) EXPECT_NEAR(display[1 + k], d.blocks[0][k], 1e-5) << "the first sample, value " << k;
    ++checked;
  }
  EXPECT_GT(checked, 0);
  EXPECT_NE(capabilities(frames).find("plan_display_samples"), std::string::npos);
}

TEST(Session, ScanCarriesPointTimes)
{
  auto c = ideal();
  c.lidar = true;
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  for (int k = 0; k < 30; ++k) s.step_cycle();
  int scans = 0;
  const auto frames = decoded(s);
  for (const auto & d : frames) {
    if (d.type != mmp::FrameType::Scan) continue;
    ++scans;
    ASSERT_EQ(d.blocks.size(), 3u);
    const auto & times = d.blocks[2];
    ASSERT_EQ(times.size(), d.blocks[1].size()) << "one time per point";
    const double span = d.header.at("t_end").get<double>() - d.header.at("t_start").get<double>();
    for (size_t i = 0; i < times.size(); ++i) {
      EXPECT_GE(times[i], 0.0f);
      EXPECT_LE(times[i], span + 1e-6);
      if (i > 0) EXPECT_GE(times[i], times[i - 1]) << "ray-time order";
    }
  }
  EXPECT_GT(scans, 0);
  EXPECT_NE(capabilities(frames).find("scan_point_times"), std::string::npos);
}

// Spec 4B-2 Task 1 review M3: the one-in-five phase restarts with each run (the demo server reuses its Session)
TEST(Session, PredictionPhaseRestartsWithTheRun)
{
  auto c = ideal();
  c.prediction = true;
  mmc::Session s(c);
  for (int run = 0; run < 2; ++run) {
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    s.set_goal(ahead(s));
    s.take_frames();
    for (int k = 0; k < 2; ++k) s.step_cycle();  // without the restart, the second run's two are cycles 2 and 3
    int predictions = 0;
    for (const auto & d : decoded(s)) predictions += d.type == mmp::FrameType::Prediction;
    EXPECT_EQ(predictions, 1) << "run " << run << ": the first B5 cycle's";
  }
}

namespace
{
using SeedFrames = std::vector<std::tuple<mmp::FrameType, json, std::vector<std::vector<float>>>>;
// Medium diagnosis Task 1: a short F2 run at the 1.05 m door, with or without the seed detail
SeedFrames run_seed_detail(bool detail)
{
  auto c = ideal();
  c.seed_detail = detail;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 150; ++k) s.step_cycle();
  SeedFrames frames;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used)) frames.emplace_back(type, h, b);
  }
  return frames;
}
}  // namespace

TEST(Session, SeedDetailAppendsToTheSeedRows)
{
  // Each seed row: the five fields of E1's trace, then slack, collision_m, torque, speed_mps, hull, iterations,
  // converged, resumed, homotopy, deepest_link, deepest_obstacle, deepest_distance, deepest_t, interrupted (review I1),
  // cost_terms (Task 4b).
  // Review M4: the values agree with each other (slack the soft maximum, the deepest row present exactly when the
  // collision violates, then distance + margin = collision_m's margin and its time on the 0.16 s grid)
  const SeedFrames plain = run_seed_detail(false), detailed = run_seed_detail(true);
  ASSERT_EQ(plain.size(), detailed.size());
  int rows = 0, violating = 0;
  for (size_t i = 0; i < plain.size(); ++i) {
    if (std::get<0>(plain[i]) != mmp::FrameType::Plans) continue;
    const json & a = std::get<1>(plain[i]).at("seeds");
    const json & b = std::get<1>(detailed[i]).at("seeds");
    ASSERT_EQ(a.size(), b.size()) << "frame " << i;
    for (size_t r = 0; r < a.size(); ++r, ++rows) {
      ASSERT_EQ(a[r].size(), 5u);
      ASSERT_EQ(b[r].size(), 20u);
      for (size_t k = 0; k < 5; ++k) EXPECT_EQ(a[r][k], b[r][k]) << "frame " << i << " row " << r << " field " << k;
      const json & row = b[r];
      const double slack = row[5], collision = row[6], torque = row[7], speed = row[8];
      EXPECT_DOUBLE_EQ(slack, std::max({collision, torque, speed})) << "frame " << i << " row " << r;
      EXPECT_TRUE(row[10].is_number_integer());  // iterations
      EXPECT_TRUE(row[13].is_string());          // homotopy
      EXPECT_TRUE(row[18] == 0 || row[18] == 1);  // interrupted
      // Task 4b: the cost terms, an object; with the slack penalty they add up to the merit (medium.yaml's weights:
      // slack 1000, slack_quadratic 10000 for each of the four kinds)
      ASSERT_TRUE(row[19].is_object());
      EXPECT_TRUE(row[19].contains("progress"));
      if (row[1].is_number()) {
        double total = 0.0;
        for (const auto & [name, value] : row[19].items()) total += value.get<double>();
        for (const int k : {6, 7, 8, 9}) {  // collision, torque, speed, hull (Violations::penalty)
          const double v = row[k].get<double>();
          total += 1000.0 * v + 0.5 * 10000.0 * v * v;
        }
        EXPECT_NEAR(total, row[1].get<double>(), 1e-6 * std::max(1.0, std::abs(row[1].get<double>())))
          << "frame " << i << " row " << r;
      }
      if (collision > 0.0) {
        ++violating;
        EXPECT_FALSE(row[15].get<std::string>().empty()) << "frame " << i << " row " << r;
        EXPECT_NEAR(collision + row[16].get<double>(), 0.05, 1e-9);  // the arm and panel rows' margin (medium.yaml)
        const double t = row[17];
        EXPECT_NEAR(t / 0.16, std::round(t / 0.16), 1e-9);
        EXPECT_GT(t, 0.0);  // review M5: stage 0 is not a row
      } else {
        EXPECT_EQ(row[15], "");
        EXPECT_TRUE(row[16].is_null());
      }
    }
  }
  EXPECT_GT(rows, 0);
  EXPECT_GT(violating, 0) << "the case must have violating seeds";
}

TEST(Session, SeedDetailLeavesOtherFramesIdentical)
{
  // Off, the Hello has no seed_detail key (as the row trace, E3 review M1); every frame but the Plans' seed rows and
  // the Hello's key is equal
  SeedFrames plain = run_seed_detail(false), detailed = run_seed_detail(true);
  ASSERT_EQ(plain.size(), detailed.size());
  for (size_t i = 0; i < plain.size(); ++i) {
    ASSERT_EQ(std::get<0>(plain[i]), std::get<0>(detailed[i])) << "frame " << i;
    json & a = std::get<1>(plain[i]);
    json & b = std::get<1>(detailed[i]);
    if (std::get<0>(plain[i]) == mmp::FrameType::Hello) {
      EXPECT_FALSE(a.at("config").contains("seed_detail"));
      EXPECT_TRUE(b.at("config").at("seed_detail").get<bool>());
      b.at("config").erase("seed_detail");
    }
    if (std::get<0>(plain[i]) == mmp::FrameType::Plans) {
      for (auto & row : b.at("seeds")) row.erase(row.begin() + 5, row.end());
    }
    EXPECT_EQ(a, b) << "frame " << i;
    EXPECT_EQ(std::get<2>(plain[i]), std::get<2>(detailed[i])) << "frame " << i;
  }
}

// --- Medium diagnosis Task 4: the fork (a setting changed from a time on, the run otherwise the same) ---
namespace
{
struct ForkRun
{
  SeedFrames frames;
  json summary;
};
ForkRun run_fork(const mmc::ForkConfig & fork, int cycles = 150, const std::string & scenario = "v2_door_105_nav")
{
  auto c = ideal();
  c.fork = fork;
  mmc::Session s(c);
  s.reset(scenario, "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < cycles && s.step_cycle(); ++k) {
  }
  ForkRun r;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used)) r.frames.emplace_back(type, h, b);
  }
  r.summary = s.summary();
  return r;
}
mmc::ForkConfig fork_at(double at, std::map<std::string, std::string> set = {}, int cycles = 0)
{
  mmc::ForkConfig f;
  f.at = at;
  f.set = std::move(set);
  f.cycles = cycles;
  return f;
}
double frame_t(const json & h) { return h.contains("t") ? h.at("t").get<double>() : -1.0; }
}  // namespace

TEST(Session, ForkWithNoSettingReproducesTheRunWhole)
{
  const ForkRun plain = run_fork({}), forked = run_fork(fork_at(1.0));
  ASSERT_EQ(plain.frames.size(), forked.frames.size());
  for (size_t i = 1; i < plain.frames.size(); ++i) {  // the Hello names the fork
    EXPECT_EQ(std::get<1>(plain.frames[i]), std::get<1>(forked.frames[i])) << "frame " << i;
    EXPECT_EQ(std::get<2>(plain.frames[i]), std::get<2>(forked.frames[i])) << "frame " << i;
  }
}

TEST(Session, ForkedRunMatchesUpToTheForkTime)
{
  const ForkRun plain = run_fork({}), forked = run_fork(fork_at(1.0, {{"iteration_budget", "5"}}));
  bool later_differs = false;
  for (size_t i = 1; i < std::min(plain.frames.size(), forked.frames.size()); ++i) {
    const json & a = std::get<1>(plain.frames[i]);
    const json & b = std::get<1>(forked.frames[i]);
    if (frame_t(a) < 1.0 - 1e-9) {
      EXPECT_EQ(a, b) << "frame " << i;
      EXPECT_EQ(std::get<2>(plain.frames[i]), std::get<2>(forked.frames[i])) << "frame " << i;
    } else if (a != b || std::get<2>(plain.frames[i]) != std::get<2>(forked.frames[i])) {
      later_differs = true;
    }
  }
  EXPECT_TRUE(later_differs) << "the setting must change the run after the fork";
}

namespace
{
// The installed wholebody_mpc.yaml with medium_speed_index `index`, the installed medium.yaml with sample_dt `dt`.
std::string b5_index_variant(const std::string & index)
{
  std::ifstream in(shipped_b5_yaml());
  const auto path = std::filesystem::temp_directory_path() / ("b5_index_" + index + ".yaml");
  std::ofstream out(path);
  for (std::string line; std::getline(in, line);)
    out << (line.rfind("medium_speed_index:", 0) == 0 ? "medium_speed_index: " + index : line) << "\n";
  return path.string();
}
// A line of the installed medium.yaml with the passage commitment off, and with it the tilt seeds, which need it
// (adopted in the campaign revision's Task 7): false for a line to drop (the seed list's continuation lines).
struct CommitmentOff
{
  bool in_seeds = false;
  bool operator()(std::string & line)
  {
    if (in_seeds) {
      in_seeds = line.find(']') == std::string::npos;
      return false;
    }
    if (line.rfind("  commitment:", 0) == 0) line = "  commitment: false";
    if (line.rfind("  tilt_seeds:", 0) == 0) {
      in_seeds = line.find(']') == std::string::npos;
      line = "  tilt_seeds: []";
    }
    return true;
  }
};
// The installed medium.yaml with sample_dt `dt` (and skid `skid` when given), passage commitment off: dt 0 and skid 50
// are F2 before slice 1.
std::string medium_dt_variant(double dt, double skid = -1.0)
{
  std::ifstream in(ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml");
  const auto path = std::filesystem::temp_directory_path() /
                    ("medium_dt_" + std::to_string(dt) + "_skid_" + std::to_string(skid) + ".yaml");
  std::ofstream out(path);
  CommitmentOff off;  // the older configurations these variants rebuild had no passage commitment
  for (std::string line; std::getline(in, line);) {
    if (line.rfind("sample_dt:", 0) == 0) line = "sample_dt: " + std::to_string(dt);
    if (skid >= 0.0 && line.rfind("  skid:", 0) == 0) line = "  skid: " + std::to_string(skid);
    if (off(line)) out << line << "\n";
  }
  return path.string();
}
}  // namespace

TEST(Session, ForkSkidReachesThePlanner)
{
  // Phase 5B Task 2: the skid fork applies to F2 at the fork: the run equal before 1.0 s, its plans different after
  // (the shipped skid is 5000 since slice 1: the fork sets the old 50)
  const ForkRun plain = run_fork({}), forked = run_fork(fork_at(1.0, {{"skid", "50"}}));
  bool plans_differ = false;
  for (size_t i = 1; i < std::min(plain.frames.size(), forked.frames.size()); ++i) {
    const json & a = std::get<1>(plain.frames[i]);
    if (frame_t(a) < 1.0 - 1e-9) {
      EXPECT_EQ(a, std::get<1>(forked.frames[i])) << "frame " << i;
    } else if (std::get<0>(plain.frames[i]) == mmp::FrameType::Plans &&
               std::get<2>(plain.frames[i]) != std::get<2>(forked.frames[i])) {
      plans_differ = true;
    }
  }
  EXPECT_TRUE(plans_differ);
}

// ---- Review plan item 2: F2's seeds side by side in the session ----
namespace
{
// The installed medium.yaml with parallel_seeds `n`
std::string medium_parallel_variant(int n)
{
  std::ifstream in(ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml");
  const auto path = std::filesystem::temp_directory_path() / ("medium_parallel_" + std::to_string(n) + ".yaml");
  std::ofstream out(path);
  for (std::string line; std::getline(in, line);) {
    if (line.rfind("parallel_seeds:", 0) == 0) line = "parallel_seeds: " + std::to_string(n);
    out << line << "\n";
  }
  return path.string();
}

// door_105 for 150 cycles (3 s, about 8 plans) with `n` workers, an iteration budget, optionally a fork
ForkRun parallel_run(int n, int budget, const mmc::ForkConfig & fork = {}, bool profile = false)
{
  auto c = ideal();
  c.medium_config = medium_parallel_variant(n);
  c.iteration_budget = budget;
  c.fork = fork;
  c.profile_timing = profile;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  s.set_goal(ahead(s));
  for (int k = 0; k < 150 && s.step_cycle(); ++k) {
  }
  ForkRun r;
  for (const auto & f : s.take_frames()) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t used = 0;
    if (mmp::decode(f, type, h, b, used)) r.frames.emplace_back(type, h, b);
  }
  r.summary = s.summary();
  return r;
}
}  // namespace

TEST(Session, ParallelSeedsChangeOnlyTheLanesKey)
{
  // 4 workers against 1, no binding budget: the same run; the Plans frames of the 4-worker run carry `lanes` (the
  // rounds' iterations per worker), the 1-worker run's none
  const ForkRun one = parallel_run(1, 1000), four = parallel_run(4, 1000);
  ASSERT_EQ(one.frames.size(), four.frames.size());
  int plans = 0;
  for (size_t i = 0; i < one.frames.size(); ++i) {
    json a = std::get<1>(one.frames[i]), b = std::get<1>(four.frames[i]);
    if (a.contains("config")) {  // Hello: the variants' paths and bytes differ
      for (const char * key : {"medium_config", "medium_config_sha256"}) {
        a.at("config").erase(key);
        b.at("config").erase(key);
      }
    }
    if (std::get<0>(four.frames[i]) == mmp::FrameType::Plans) {
      ++plans;
      EXPECT_FALSE(a.contains("lanes")) << "frame " << i;
      ASSERT_TRUE(b.contains("lanes")) << "frame " << i;
      for (const auto & round : b.at("lanes")) EXPECT_EQ(round.size(), 4u) << "frame " << i;
      b.erase("lanes");
    }
    EXPECT_EQ(a, b) << "frame " << i;
    EXPECT_EQ(std::get<2>(one.frames[i]), std::get<2>(four.frames[i])) << "frame " << i;
  }
  EXPECT_GT(plans, 3);
}

TEST(Session, ForkIterationBudgetReachesParallelSeeds)
{
  // the iteration budget forked to 5 at 1.0 s reaches the 4 workers' lanes from the next plan on
  const ForkRun plain = parallel_run(4, 30), forked = parallel_run(4, 30, fork_at(1.0, {{"iteration_budget", "5"}}));
  // Task 4 review M1: unforked, some lane spends more than 5 after the fork's time (else the bound below tests nothing)
  int above = 0;
  for (const auto & f : plain.frames)
    if (std::get<0>(f) == mmp::FrameType::Plans && frame_t(std::get<1>(f)) >= 1.0 + 0.4)
      for (const auto & round : std::get<1>(f).at("lanes"))
        for (const auto & spent : round) above += spent.get<int>() > 5;
  ASSERT_GT(above, 0) << "the unforked run never spends more than 5 in a lane after 1.4 s: the case tests nothing";
  int after = 0;
  for (size_t i = 1; i < std::min(plain.frames.size(), forked.frames.size()); ++i) {
    const json & a = std::get<1>(plain.frames[i]);
    const json & b = std::get<1>(forked.frames[i]);
    if (frame_t(a) < 1.0 - 1e-9) {
      EXPECT_EQ(a, b) << "frame " << i;
    } else if (std::get<0>(forked.frames[i]) == mmp::FrameType::Plans && frame_t(b) >= 1.0 + 0.4) {
      ++after;
      for (const auto & round : b.at("lanes"))
        for (const auto & spent : round) EXPECT_LE(spent.get<int>(), 5) << "frame " << i;
    }
  }
  EXPECT_GT(after, 0);
}

TEST(Session, RoundWallTimesGoToTheSummaryOnlyWhenProfiled)
{
  // no wall clock in the run log: the rounds' wall times are the summary's, with profile_timing and 4 workers only; a
  // budget of 0 (the time cap only) is accepted
  const ForkRun profiled = parallel_run(4, 0, {}, true), plain = parallel_run(4, 0), serial = parallel_run(1, 0, {}, true);
  ASSERT_TRUE(profiled.summary.contains("medium_round_wall_s"));
  EXPECT_GT(profiled.summary.at("medium_round_wall_s").size(), 3u);
  for (const auto & cycle : profiled.summary.at("medium_round_wall_s")) EXPECT_GE(cycle.size(), 1u);
  EXPECT_FALSE(plain.summary.contains("medium_round_wall_s"));
  EXPECT_FALSE(serial.summary.contains("medium_round_wall_s"));
  EXPECT_TRUE(profiled.summary.contains("medium_solve_s"));
}

TEST(Session, ForkHeadingWeightReachesB5)
{
  // Review-fixes mouth investigation: B5's heading weight from 1.0 s: the run equal before, B5's motion different after
  const ForkRun plain = run_fork({}), forked = run_fork(fork_at(1.0, {{"b5_heading_weight", "10"}}));
  bool states_differ = false;
  for (size_t i = 1; i < std::min(plain.frames.size(), forked.frames.size()); ++i) {
    const json & a = std::get<1>(plain.frames[i]);
    if (frame_t(a) < 1.0 - 1e-9) {
      EXPECT_EQ(a, std::get<1>(forked.frames[i])) << "frame " << i;
    } else if (std::get<0>(plain.frames[i]) == mmp::FrameType::State &&
               std::get<2>(plain.frames[i]) != std::get<2>(forked.frames[i])) {
      states_differ = true;
    }
  }
  EXPECT_TRUE(states_differ);
}

TEST(Session, ForkPlanExtraReachesF2)
{
  // Review-fixes mouth investigation: medium_plan_extra from 1.0 s: the run equal before; F2's plans after carry the
  // verdict at B5's margins (feasible_b5, written with a planning extra), the plans before do not. B5's judgement
  // (b5_medium_feasibility) is ClosedLoop.B5JudgingAtItsOwnMarginsFollowsPlansInfeasibleOnlyAtF2sExtra's.
  const ForkRun plain = run_fork({}),
                forked = run_fork(fork_at(1.0, {{"medium_plan_extra", "0.03"}, {"b5_medium_feasibility", "b5"}}));
  int after = 0;
  for (size_t i = 1; i < std::min(plain.frames.size(), forked.frames.size()); ++i) {
    const json & a = std::get<1>(plain.frames[i]);
    const json & b = std::get<1>(forked.frames[i]);
    if (frame_t(a) < 1.0 - 1e-9) {
      EXPECT_EQ(a, b) << "frame " << i;
    } else if (std::get<0>(forked.frames[i]) == mmp::FrameType::Plans) {
      EXPECT_TRUE(b.contains("feasible_b5")) << "frame " << i;
      EXPECT_FALSE(a.contains("feasible_b5")) << "frame " << i;
      ++after;
    }
  }
  EXPECT_GT(after, 0);
}

TEST(Session, OneCycleForkStopsAfterOnePlan)
{
  const ForkRun r = run_fork(fork_at(1.0, {{"iteration_budget", "60"}}, 1), 400);
  int after = 0;
  for (const auto & f : r.frames)
    if (std::get<0>(f) == mmp::FrameType::Plans && frame_t(std::get<1>(f)) >= 1.0 - 1e-9) ++after;
  EXPECT_EQ(after, 1);
  EXPECT_EQ(r.summary.at("end_status"), "forked");
  EXPECT_LT(r.summary.at("time_s").get<double>(), 2.0);
}

TEST(Session, ForkIsRecordedInHelloAndSummary)
{
  const ForkRun r = run_fork(fork_at(1.0, {{"medium_arm_margin", "0.04"}}, 2), 400);
  const json & hello = std::get<1>(r.frames.front());
  EXPECT_DOUBLE_EQ(hello.at("config").at("fork").at("at").get<double>(), 1.0);
  EXPECT_EQ(hello.at("config").at("fork").at("set").at("medium_arm_margin"), "0.04");
  EXPECT_EQ(hello.at("config").at("fork").at("cycles"), 2);
  const json & f = r.summary.at("fork");
  EXPECT_GE(f.at("applied_t").get<double>(), 1.0);
  EXPECT_LT(f.at("applied_t").get<double>(), 1.0 + 0.4 + 1e-9);  // the next medium cycle
  EXPECT_EQ(f.at("cycle_wall_s").size(), 2u);
  EXPECT_EQ(f.at("deadline_cut_cycles"), 0);
  const ForkRun plain = run_fork({});
  EXPECT_FALSE(std::get<1>(plain.frames.front()).at("config").contains("fork")) << "no key without a fork";
  EXPECT_FALSE(plain.summary.contains("fork"));
}

TEST(Session, UnknownForkKeyIsRejected)
{
  for (const auto & set : std::vector<std::map<std::string, std::string>>{
         {{"no_such_key", "1"}}, {{"medium_arm_margin", "abc"}}, {{"iteration_budget", "0"}}, {{"max_iter", "-3"}},
         {{"b5_max_infeasible_s", "-0.5"}}, {{"seeds", "no_such_seed"}}, {{"full_every_cycle", "2"}},
         // Task 4 review I1: B5's margin would not reach the realistic plant's arm hold; M1: above the base margin
         {{"b5_arm_margin", "0.03"}}, {{"medium_arm_margin", "0.5"}}, {{"waiting_iterations", "0"}},
         {{"b5_medium_speed_index", "frame"}}, {{"skid", "-1"}}, {{"skid", "abc"}},
         // review-fixes mouth investigation
         {{"medium_plan_extra", "-0.01"}}, {{"medium_plan_extra", "abc"}}, {{"b5_medium_feasibility", "maybe"}},
         {{"b5_heading_weight", "-1"}}, {{"b5_heading_weight", "inf"}}}) {
    auto c = ideal();
    c.fork = fork_at(1.0, set);
    EXPECT_THROW(
      {
        mmc::Session s(c);
        s.reset("v2_door_105_nav", "", std::nullopt, 1);
      },
      std::invalid_argument)
      << set.begin()->first << "=" << set.begin()->second;
  }
}

TEST(Session, ForkAfterTheEndIsReportedNotApplied)
{
  const ForkRun r = run_fork(fork_at(1e6, {{"iteration_budget", "60"}}));
  EXPECT_TRUE(r.summary.at("fork").at("applied_t").is_null());
}

TEST(Session, ForkAppliesInAGeneratedRun)
{
  // a lattice session: the fork applies at the first medium cycle at or after T, whichever stepper runs it
  auto c = ideal();
  c.generated_routes = true;
  c.auto_goal = true;
  c.fork = fork_at(0.5, {{"iteration_budget", "60"}});
  mmc::Session s(c);
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  for (int k = 0; k < 200 && s.advance(); ++k) {
  }
  const json f = s.summary().at("fork");
  ASSERT_FALSE(f.at("applied_t").is_null());
  EXPECT_GE(f.at("applied_t").get<double>(), 0.5);
}

TEST(Session, ForkB5LimitReachesTheStepper)
{
  // e3_gap_turn_4 seed 14 (the stalled reference): F2 infeasible from 14.4 s, B5 falls back ("infeasible") 2 s later;
  // with b5_max_infeasible_s -1 from 14.0 s B5 keeps following F2's plans (the configuration before slice 1)
  auto run = [](const mmc::ForkConfig & fork) {
    auto c = ideal();
    c.mode = mmp::PlantMode::Realistic;
    c.fork = fork;
    c.b5_config = b5_index_variant("arc");
    c.medium_config = medium_dt_variant(0.0, 50.0);
    mmc::Session s(c);
    s.reset("e3_gap_turn_4", "", std::nullopt, 14);
    std::vector<double> fallbacks;
    while (s.step_cycle() && s.time() < 20.0) {
    }
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Event && h.value("event", "") == "fallback" &&
          h.value("reason", "") == "infeasible")
        fallbacks.push_back(h.at("t").get<double>());
    }
    return fallbacks;
  };
  const auto plain = run({}), forked = run(fork_at(14.0, {{"b5_max_infeasible_s", "-1"}}));
  ASSERT_FALSE(plain.empty()) << "the reference falls back";
  EXPECT_GT(plain.front(), 14.0);
  for (const double t : forked) EXPECT_LT(t, 14.0) << "no infeasible fallback after the fork";
}

TEST(Session, ForkB5SpeedIndexReachesTheStepper)
{
  // Phase 5B Task 2: e3_gap_turn_2 seed 12 (a speed standstill of the diagnosis, stopped at 15.28 s): the arc index
  // keeps the base there; b5_medium_speed_index time from the stop moves it on within 5 s (with the breakaway floor,
  // fff0cec: 0.094 m against arc's 0.025 m; the floor-free lift had 0.12 m).
  auto moved = [](const mmc::ForkConfig & fork) {
    auto c = ideal();
    c.mode = mmp::PlantMode::Realistic;
    c.fork = fork;
    // the standstill's configuration (before slice 1: B5 by arc, F2 with skid 50 and no time samples)
    c.b5_config = b5_index_variant("arc");
    c.medium_config = medium_dt_variant(0.0, 50.0);
    mmc::Session s(c);
    s.reset("e3_gap_turn_2", "", std::nullopt, 12);
    while (s.time() < 15.28 && s.step_cycle()) {
    }
    const Eigen::Vector2d at_stop = s.plant().state().head<2>();
    while (s.time() < 20.28 && s.step_cycle()) {
    }
    return (s.plant().state().head<2>() - at_stop).norm();
  };
  const double plain = moved({}), forked = moved(fork_at(15.28, {{"b5_medium_speed_index", "time"}}));
  EXPECT_LT(plain, 0.04) << "the standstill reproduced";
  EXPECT_GT(forked, 0.07) << "plain " << plain;
  EXPECT_GT(forked, 2.5 * plain);
}


TEST(Session, TrajectoryIndexAndTimeSamplesComeTogether)
{
  // Phase 5B Task 2a review I3: B5's trajectory index needs F2's time samples (without them a planned wait's arm motion
  // is read late, the swing after the wait), and the arc index must not get them (index_at would pick among timed
  // samples at one arc position by sub-millimetre drift): either mismatch is refused at reset, the fork's too
  auto reset_with = [](const std::string & b5, const std::string & medium, const mmc::ForkConfig & fork = {}) {
    auto c = ideal();
    c.b5_config = b5;
    c.medium_config = medium;
    c.fork = fork;
    mmc::Session s(c);
    s.reset("v2_door_105_nav", "", std::nullopt, 1);
  };
  const std::string arc = b5_index_variant("arc"), trajectory = b5_index_variant("trajectory");
  EXPECT_THROW(reset_with(trajectory, medium_dt_variant(0.0)), std::invalid_argument);
  EXPECT_THROW(reset_with(arc, medium_dt_variant(0.2)), std::invalid_argument);
  EXPECT_NO_THROW(reset_with(trajectory, medium_dt_variant(0.2)));
  EXPECT_NO_THROW(reset_with(arc, medium_dt_variant(0.0)));
  EXPECT_NO_THROW(reset_with("", "")) << "the shipped defaults (slice 1) are paired";
  // a fork to the trajectory index: without time samples a mismatch after the fork, with them one before it
  EXPECT_THROW(reset_with(arc, medium_dt_variant(0.0), fork_at(1.0, {{"b5_medium_speed_index", "trajectory"}})),
               std::invalid_argument);
  EXPECT_THROW(reset_with(arc, medium_dt_variant(0.2), fork_at(1.0, {{"b5_medium_speed_index", "trajectory"}})),
               std::invalid_argument);
}

TEST(Session, PlanFrameCarriesThePassageOnlyWithTheSwitch)
{
  // Phase 5B slice 3a: with passage.commitment the Plans header names the cycle's start arc length (s0) and, with a
  // passage ahead, the passage ([s_start, s_end, s_narrowest]) and each seed's passable (null: not judged); without the
  // switch none of them (the default logs stay byte-identical)
  auto plans = [](const std::string & medium) {
    auto c = ideal();
    c.medium_config = medium;
    mmc::Session s(c);
    s.reset("e3_gap_straight_4", "", std::nullopt, 1);  // E3's 0.42 m gap about 5 m ahead of the start
    const auto & x = s.start_state();
    s.set_goal({x(0) + 7.0 * std::cos(x(2)), x(1) + 7.0 * std::sin(x(2)), x(2)});
    for (int k = 0; k < 500 && s.step_cycle(); ++k) {  // 10 s of 20 ms steps: the gap enters F2's reach at about 6 s
    }
    std::vector<json> out;
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Plans) out.push_back(h);
    }
    return out;
  };
  // the switch both ways on the shipped profile (on by default since Phase 5B checkpoint 3)
  auto with_switch = [](bool on) {
    std::ifstream in(ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml");
    const auto path = std::filesystem::temp_directory_path() / (on ? "medium_passage_on.yaml" : "medium_passage_off.yaml");
    std::ofstream out(path);
    CommitmentOff off;
    for (std::string line; std::getline(in, line);)
      if (on || off(line)) out << line << "\n";  // on: the installed file as it is
    return path.string();
  };
  const auto plain = plans(with_switch(false)), on = plans(with_switch(true));
  ASSERT_FALSE(plain.empty());
  ASSERT_FALSE(on.empty());
  for (const auto & h : plain) EXPECT_FALSE(h.contains("s0") || h.contains("passage") || h.contains("passable"));
  int with_passage = 0, judged = 0;
  for (const auto & h : on) {
    ASSERT_TRUE(h.contains("s0"));
    if (!h.contains("passage")) continue;
    ++with_passage;
    ASSERT_EQ(h.at("passage").size(), 3u);
    ASSERT_TRUE(h.contains("passable"));
    EXPECT_EQ(h.at("passable").size(), h.at("seeds").size());
    for (const auto & v : h.at("passable")) judged += v.is_boolean();
  }
  EXPECT_GT(with_passage, 0) << "the 0.42 m gap is a passage for the face-on comfort pose";
  EXPECT_GT(judged, 0) << "seeds that end committed to it are judged (Task 6 review)";
}

TEST(Session, PlanFrameCarriesFeasibleB5OnlyWithExtra)
{
  // Phase 5B slice 2: the Plans frame header names feasible_b5 only with margins.plan_extra_arm > 0 (the default logs
  // stay byte-identical)
  auto plans = [](const std::string & medium) {
    auto c = ideal();
    c.medium_config = medium;
    mmc::Session s(c);
    s.reset("v2_door_105_nav", "", std::nullopt, 1);
    s.set_goal(ahead(s));
    for (int k = 0; k < 40 && s.step_cycle(); ++k) {
    }
    std::vector<json> out;
    for (const auto & f : s.take_frames()) {
      mmp::FrameType type{};
      json h;
      std::vector<std::vector<float>> b;
      size_t used = 0;
      if (mmp::decode(f, type, h, b, used) && type == mmp::FrameType::Plans) out.push_back(h);
    }
    return out;
  };
  std::ifstream in(ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml");
  const auto path = std::filesystem::temp_directory_path() / "medium_extra_002.yaml";
  {
    std::ofstream out(path);
    for (std::string line; std::getline(in, line);)
      out << (line.rfind("  plan_extra_arm:", 0) == 0 ? std::string("  plan_extra_arm: 0.02") : line) << "\n";
  }
  const auto plain = plans(""), wide = plans(path.string());
  ASSERT_FALSE(plain.empty());
  ASSERT_FALSE(wide.empty());
  for (const auto & h : plain) EXPECT_FALSE(h.contains("feasible_b5"));
  for (const auto & h : wide) {
    ASSERT_TRUE(h.contains("feasible_b5"));
    if (h.at("status") == "ok") EXPECT_TRUE(h.at("feasible_b5").get<bool>()) << "ok at 0.07 is ok at 0.05";
  }
}


// Phase 5C Task 1: the summary's per-worker statistics. In the walk-in (the worker does not yield) the worker walks into
// the robot: its contact ticks split by whether the robot was moving or stopped, and the split covers every State frame
// with a contact (the only thing to touch in the open spine is the worker). Summary only.
TEST(Session, WorkerStatsSplitContactsMovingAndStopped)
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = true;
  c.stop_check = true;
  c.movers_yield = false;
  c.worker_policy = false;  // the walk-in as it was before the policy (with it the robot is out of the worker's path)
  c.log_path = (std::filesystem::temp_directory_path() / "test_session_walk_in.mmlog").string();
  json r;
  {
    mmc::Session s(c);
    s.reset("v2_worker_walks_in_nav", "", std::nullopt, 1);
    bool ended = false, more = true;
    while (s.time() < 90.0 && !ended && more) {
      more = s.advance();
      for (const auto & e : s.take_events()) {
        const std::string name = e.at("event");
        ended |= name == "goal_reached" || name == "failed" || name == "timeout";
      }
    }
    r = s.summary();
  }
  ASSERT_TRUE(r.contains("worker_stats"));
  ASSERT_EQ(r.at("worker_stats").size(), 1u);
  const json & w = r.at("worker_stats").front();
  EXPECT_EQ(w.at("name"), "walking_in_worker");
  for (const char * key : {"min_robot_m", "min_panel_m", "median_robot_m", "stopped_near_s"}) EXPECT_TRUE(w.contains(key)) << key;
  const long moving = w.at("contact_ticks_moving"), stopped = w.at("contact_ticks_stopped");
  long frames_with_contact = 0;
  mmp::RunLogReader log(c.log_path);
  std::string frame;
  while (log.next(frame)) {
    mmp::FrameType type{};
    json h;
    std::vector<std::vector<float>> b;
    size_t consumed = 0;
    if (mmp::decode(frame, type, h, b, consumed) && type == mmp::FrameType::State && h.at("contacts").get<int>() > 0)
      ++frames_with_contact;
  }
  std::filesystem::remove(c.log_path);
  EXPECT_GT(moving + stopped, 0);
  EXPECT_EQ(moving + stopped, frames_with_contact);
  EXPECT_LE(w.at("min_robot_m").get<double>(), 0.0 + 1e-9);  // touched
  EXPECT_LE(w.at("min_robot_m").get<double>(), w.at("min_panel_m").get<double>());
}

// Phase 5C Task 1 review I1: a worker that does not yield shoves a braked robot along, so the measured speed cannot say
// whether the robot was stopped. A contact tick is "stopped" when the contact began with the robot measured at rest and
// the command in effect is still a stop; anything else is "moving". Mutants: the measured speed at the tick; the
// command alone (a robot that drove into the worker and then braked)
TEST(ContactSplit, AShovedBrakedRobotIsStoppedAndADrivingOneIsMoving)
{
  using Tick = mmc::ContactSplit::Tick;
  mmc::ContactSplit shoved;
  EXPECT_EQ(shoved.step(false, true, true), Tick::None);
  EXPECT_EQ(shoved.step(true, true, true), Tick::Stopped);    // it stood, braked: the worker walked into it
  EXPECT_EQ(shoved.step(true, false, true), Tick::Stopped);   // pushed along at 0.5 m/s, still braked: stopped
  EXPECT_EQ(shoved.step(true, false, false), Tick::Moving);   // it drives off while touching: moving
  EXPECT_EQ(shoved.step(true, false, true), Tick::Stopped);   // braked again within the same contact
  EXPECT_EQ(shoved.step(false, false, true), Tick::None);

  mmc::ContactSplit drove;  // the robot drove into the worker, then braked while touching: moving throughout
  EXPECT_EQ(drove.step(true, false, false), Tick::Moving);
  EXPECT_EQ(drove.step(true, false, true), Tick::Moving);
  EXPECT_EQ(drove.step(true, true, true), Tick::Moving);
  EXPECT_EQ(drove.step(false, true, true), Tick::None);
  EXPECT_EQ(drove.step(true, true, true), Tick::Stopped);  // a new contact, begun at rest
}

// ---- Phase 5C Task 4 (design D3, G3): the worker policy in a run (MuJoCo plant, realistic, lattice routes, given) ----
namespace
{
mmc::SessionConfig worker_cell(bool policy, bool movers_yield = true)
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = true;
  c.stop_check = true;
  c.movers_yield = movers_yield;
  c.worker_policy = policy;
  return c;
}
// Runs the cell's own goal to its end (or `limit_s`); the summary.
json run_worker_cell(const mmc::SessionConfig & c, const std::string & scenario, double limit_s, uint64_t seed = 1)
{
  mmc::Session s(c);
  s.reset(scenario, "", std::nullopt, seed);
  bool ended = false, more = true;
  while (s.time() < limit_s && !ended && more) {
    more = s.advance();
    for (const auto & e : s.take_events()) {
      const std::string name = e.at("event");
      ended |= name == "goal_reached" || name == "failed" || name == "timeout";
    }
  }
  return s.summary();
}
}  // namespace

TEST(Session, PeopleFirstAtTheCrossing)
{
  // the crossing worker's path is kept clear: the robot reaches, the worker is never held, nothing touches, and the
  // panel stays well away from the worker. Mutant: the policy not wired (the baseline's smallest distance)
  const json r = run_worker_cell(worker_cell(true), "v2_worker_crossing_nav", 120.0);
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_EQ(r.at("plant_contacts").get<long>(), 0);
  EXPECT_EQ(r.at("plant_substep_contacts").get<long>(), 0);
  EXPECT_DOUBLE_EQ(r.at("mover_status").front().at("blocked_s").get<double>(), 0.0);
  // without the policy the panel comes within 0.66 m of this worker (the Task 4 review: 0.3 could not fail)
  EXPECT_GE(r.at("worker_stats").front().at("min_panel_m").get<double>(), 0.85);
  EXPECT_TRUE(r.at("worker_policy").at("on").get<bool>());
}

TEST(Session, CutInWorkerIsNotHeld)
{
  // the cut-in with a worker who gives way (the baseline: held about a minute, a deadlock, in 20 of 20 runs): with
  // the policy the worker walks on within 20 s and the run reaches
  const json r = run_worker_cell(worker_cell(true), "v2_worker_cuts_in_nav", 120.0);
  EXPECT_TRUE(r.at("reached").get<bool>());
  EXPECT_LT(r.at("mover_status").front().at("blocked_s").get<double>(), 20.0);
  EXPECT_EQ(r.at("worker_stats").front().at("contact_ticks_moving").get<long>(), 0);
}

TEST(Session, WorkerPolicyLeavesACellWithoutWorkersAlone)
{
  // anti-goal 2: with the switch on, a cell without workers runs frame for frame as with it off
  const auto frames_of = [](bool policy) {
    auto c = ideal();
    c.worker_policy = policy;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    s.set_goal(ahead(s));
    while (s.step_cycle()) {
    }
    auto frames = s.take_frames();
    EXPECT_GT(frames.size(), 100u);
    frames.erase(frames.begin());  // the Hello names the switch
    return frames;
  };
  EXPECT_EQ(frames_of(true), frames_of(false));
}

// ---- Phase 5C Task 5 (design G1, G2, D2): around a standing worker, wait, another route, "blocked", resume ----
namespace
{
struct WorkerRun
{
  json summary;
  std::vector<json> events;
  long count(const std::string & name) const
  {
    return std::count_if(events.begin(), events.end(), [&](const json & e) { return e.at("event") == name; });
  }
  double first(const std::string & name) const
  {
    for (const auto & e : events)
      if (e.at("event") == name) return e.at("t").get<double>();
    return std::numeric_limits<double>::quiet_NaN();
  }
};
// Runs `s` until its goal ends or `limit_s`; every event. (advance() is false for the one tick in which the executor
// ends a leg of the route: the plant did not step, the next tick drives on. Three such ticks running: nothing runs.)
void run_until(mmc::Session & s, double limit_s, std::vector<json> & events)
{
  bool ended = false;
  int idle = 0;
  while (s.time() < limit_s && !ended && idle < 3) {
    idle = s.advance() ? 0 : idle + 1;
    for (auto & e : s.take_events()) {
      const std::string name = e.at("event");
      ended |= name == "goal_reached" || name == "failed" || name == "timeout";
      events.push_back(std::move(e));
    }
  }
}
WorkerRun run_worker_goal(const std::string & scenario, double limit_s)
{
  mmc::Session s(worker_cell(true));
  s.reset(scenario, "", std::nullopt, 1);
  WorkerRun r;
  run_until(s, limit_s, r.events);
  r.summary = s.summary();
  return r;
}
}  // namespace

TEST(Session, StoppedWorkerIsPassedBeside)
{
  // G1 step 1: a worker stops in the robot's lane on the 5 m spine. The route is planned again with the worker's
  // clearance in the map and passes beside it; no waiting for the long way, no creeping up. Baseline without the
  // policy: 15 of 20 squeeze past at B5's margins; with Task 4 alone: 0 of 20 (the robot waits behind the worker)
  const WorkerRun r = run_worker_goal("v2_worker_stops_in_lane_nav", 120.0);
  EXPECT_TRUE(r.summary.at("reached").get<bool>());
  const json & p = r.summary.at("worker_policy");
  EXPECT_GE(p.at("passes_beside").get<long>(), 1);
  EXPECT_EQ(p.at("detours").get<long>(), 0);
  EXPECT_EQ(p.at("blocked_events").get<long>(), 0);
  EXPECT_GE(r.summary.at("worker_stats").front().at("min_robot_m").get<double>(), 0.3);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  EXPECT_EQ(r.count("failed"), 0);
  // at once: the route beside is taken within a second of the block, not at the wait's end (the Task 5 review)
  double beside_at = std::numeric_limits<double>::quiet_NaN();
  for (const auto & e : r.events)
    if (e.at("event") == "route_accepted" && e.at("t").get<double>() > 1.0 && std::isnan(beside_at)) beside_at = e.at("t").get<double>();
  EXPECT_LT(beside_at - p.at("first_block_s").get<double>(), 1.0);
}

TEST(Session, HallwayWorkerWhoLeavesResumes)
{
  // G1 step 2 and G2: the 2.0 m hallway leaves no room to pass. The robot waits; the worker leaves within the 10 s;
  // the block lifts and the robot goes on by the short way: no detour, no "blocked"
  const WorkerRun r = run_worker_goal("v2_worker_hallway_leaves_nav", 300.0);
  EXPECT_TRUE(r.summary.at("reached").get<bool>());
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("detours").get<long>(), 0);
  EXPECT_EQ(p.at("blocked_events").get<long>(), 0);
  EXPECT_GE(p.at("blocks").get<long>(), 1);  // it did wait for the worker
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  EXPECT_LT(r.summary.at("time_s").get<double>(), 140.0);  // the short way (the long one takes about 220 s)
}

TEST(Session, HallwayWorkerWhoStaysDetoursOrReportsBlocked)
{
  // G1 steps 3 and 4: the worker stays. After 10 s of waiting the robot takes the long way if the search finds it, or
  // reports "blocked" and keeps the goal (either outcome is accepted; the results name the one found). Never a contact,
  // never a failed goal, nothing before the 10 s
  const WorkerRun r = run_worker_goal("v2_worker_hallway_stays_nav", 160.0);
  const json & p = r.summary.at("worker_policy");
  const long detours = p.at("detours").get<long>(), blocked = p.at("blocked_events").get<long>();
  EXPECT_TRUE(detours >= 1 || blocked == 1) << p.dump();
  EXPECT_EQ(r.count("failed"), 0);
  EXPECT_EQ(r.count("blocked"), blocked);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  const double first_block = p.at("first_block_s").get<double>();
  if (blocked == 1) EXPECT_GE(r.first("blocked"), first_block + 10.0 - 0.05);
  if (detours >= 1) EXPECT_GE(p.at("first_detour_s").get<double>(), first_block + 10.0 - 0.05);
  EXPECT_GE(r.summary.at("worker_stats").front().at("min_robot_m").get<double>(), 0.3);
}

TEST(Session, HallwayWorkerClearOfTheDoorIsPassedTheLongWay)
{
  // The whole-branch review's I7: G1 step 3 driven to its end. The worker stands for good at the C1 junction, clear of
  // R4's door (the stays cell's worker closes the door with its clearance, so no long way exists there). After the
  // 10 s the robot turns back down C1, takes the spine, door B and the east bay, and reaches R4 from the east: the long
  // way, nothing before the 10 s, no contact, never closer to the worker than its clearance allows
  const WorkerRun r = run_worker_goal("v2_worker_hallway_detour_nav", 420.0);
  const json & p = r.summary.at("worker_policy");
  EXPECT_GE(p.at("detours").get<long>(), 1) << p.dump();
  EXPECT_EQ(r.count("goal_reached"), 1) << (r.events.empty() ? std::string("no event") : r.events.back().dump());
  EXPECT_EQ(r.count("failed"), 0);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  EXPECT_GE(p.at("first_detour_s").get<double>(), p.at("first_block_s").get<double>() + 10.0 - 0.05);
  EXPECT_GE(r.summary.at("worker_stats").front().at("min_robot_m").get<double>(), 0.3);
}

TEST(Session, OnTheLongWayAPerceivedWorkerBehindTheRobotIsNoReasonToTurnBack)
{
  // The same cell through the lidar. Once the robot has turned away, the track of the worker (standing for good) is
  // half hidden behind the robot and wanders up to 0.8 m: no evidence that the worker left. The long way is kept: one
  // long way, no turning back, the goal reached, no contact. Seen failing with the re-plan of G2 acted on in this
  // condition too: the robot turned back to the worker twice (3 long ways, 2 re-plans, 35 s later at the goal)
  auto c = worker_cell(true);
  c.lidar = true;
  c.perception = mmc::PerceptionCondition::Perceived;
  mmc::Session s(c);
  s.reset("v2_worker_hallway_detour_nav", "", std::nullopt, 1);
  WorkerRun r;
  run_until(s, 420.0, r.events);
  const json p = s.summary().at("worker_policy");
  EXPECT_EQ(p.at("detours").get<long>(), 1) << p.dump();
  EXPECT_EQ(p.at("resumes").get<long>(), 0) << p.dump();
  EXPECT_EQ(r.count("goal_reached"), 1) << (r.events.empty() ? std::string("no event") : r.events.back().dump());
  EXPECT_EQ(s.summary().at("plant_contacts").get<long>(), 0);
}

TEST(Session, WorkerOnTheGoalHoldsAndReportsBlocked)
{
  // Review Focus 3: the worker stops 0.3 m from the goal (the goal's footprint is in its clearance). No route ends
  // there: the robot holds short, reports "blocked" once after the wait, and the goal is not failed; no other goal
  // pose is invented
  auto c = worker_cell(true);
  c.auto_goal = false;
  mmc::Session s(c);
  s.reset("v2_worker_stops_in_lane_nav", "", std::nullopt, 1);  // the worker stops at (-12.25, 0)
  s.set_goal({-11.7, 0.0, 0.0});
  std::vector<json> events;
  run_until(s, 70.0, events);
  const json r = s.summary();
  const auto count = [&](const std::string & name) {
    return std::count_if(events.begin(), events.end(), [&](const json & e) { return e.at("event") == name; });
  };
  EXPECT_EQ(count("blocked"), 1);
  EXPECT_EQ(count("failed"), 0);
  EXPECT_EQ(count("goal_reached"), 0);
  EXPECT_EQ(r.at("worker_policy").at("blocked_events").get<long>(), 1);
  EXPECT_EQ(r.at("plant_contacts").get<long>(), 0);
  EXPECT_TRUE(s.active());  // the goal lives on to its deadline
  EXPECT_GE(r.at("worker_stats").front().at("min_robot_m").get<double>(), 0.3);
  // a destination asked for where the worker now stands is refused like one inside any obstacle (the block is in
  // the route map), and the goal that waits goes on waiting
  s.set_goal({-11.7, 0.0, 0.0});
  run_until(s, s.time() + 1.0, events);
  EXPECT_EQ(count("goal_rejected"), 1);
  EXPECT_EQ(count("goal_accepted"), 1);
  EXPECT_TRUE(s.active());
}

TEST(Session, WorkerBlocksClearOnResetAndNewGoal)
{
  // Review Focus 4: no block outlives the run or the goal it was made for. A new goal starts the wait again: 6 s
  // into the wait behind the hallway's worker the same destination is asked for again; 4 s later the first goal's 10 s
  // are over, but neither the long way is taken nor "blocked" reported for the new goal yet. A reset empties the
  // blocks (the route map is built anew with every reset)
  auto c = worker_cell(true);
  c.auto_goal = false;
  mmc::Session s(c);
  s.reset("v2_worker_hallway_stays_nav", "", std::nullopt, 1);
  const mobile_manipulator_navigation::Pose2 r4{7.825, 15.2, 1.570796};
  s.set_goal(r4);
  std::vector<json> events;
  while (s.worker_blocks().empty() && s.time() < 100.0) run_until(s, s.time() + 0.5, events);
  ASSERT_FALSE(s.worker_blocks().empty());
  const double blocked_from = s.time();
  run_until(s, blocked_from + 6.0, events);
  s.set_goal(r4);
  const double new_goal_at = s.time();
  run_until(s, new_goal_at + 8.0, events);  // 14 s after the block began, 8 s into the new goal's wait
  const auto count = [&](const std::string & name) {
    return std::count_if(events.begin(), events.end(), [&](const json & e) { return e.at("event") == name; });
  };
  EXPECT_EQ(count("goal_accepted"), 2);
  EXPECT_EQ(count("blocked"), 0);
  EXPECT_EQ(s.summary().at("worker_policy").at("detours").get<long>(), 0);
  EXPECT_FALSE(s.worker_blocks().empty());
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  EXPECT_TRUE(s.worker_blocks().empty());
  EXPECT_EQ(s.summary().at("worker_policy").at("blocks").get<long>(), 0);
}

TEST(Session, TheLongWayIsHeldBackUntilTheWaitEnds)
{
  // G1 step 3 (the Task 5 review: the branch no other test reaches). The destination lies in hallway H beyond the
  // standing worker; the only other way is back down C1, along the spine, through door B and the east bay. That route
  // is found, held back while the worker has blocked the way for less than 10 s, and taken at the wait's end: one
  // long way, no "blocked", nothing before the 10 s. Mutant: a route found while blocked adopted at once
  auto c = worker_cell(true);
  c.auto_goal = false;
  mmc::Session s(c);
  s.reset("v2_worker_hallway_stays_nav", "", std::nullopt, 1);
  s.set_goal({12.0, 12.65, 0.0});
  std::vector<json> events;
  while (s.worker_blocks().empty() && s.time() < 100.0) run_until(s, s.time() + 0.5, events);
  ASSERT_FALSE(s.worker_blocks().empty());
  run_until(s, s.time() + 25.0, events);
  const json p = s.summary().at("worker_policy");
  EXPECT_EQ(p.at("detours").get<long>(), 1);
  EXPECT_EQ(p.at("blocked_events").get<long>(), 0);
  EXPECT_GE(p.at("first_detour_s").get<double>(), p.at("first_block_s").get<double>() + 10.0 - 0.05);
  EXPECT_LT(p.at("first_detour_s").get<double>(), p.at("first_block_s").get<double>() + 16.0);
}

// ---- Phase 5C, the whole-branch review ----
namespace
{
// The installed medium.yaml with `from` replaced by `to`, as a file of its own.
std::string medium_config_with(const std::string & name, const std::string & from, const std::string & to)
{
  std::ifstream in(ament_index_cpp::get_package_share_directory("mobile_manipulator_medium") + "/config/medium.yaml");
  std::stringstream text;
  text << in.rdbuf();
  std::string yaml = text.str();
  const auto at = yaml.find(from);
  EXPECT_NE(at, std::string::npos) << from;
  if (at != std::string::npos) yaml.replace(at, from.size(), to);
  const std::string path = ::testing::TempDir() + name;
  std::ofstream(path) << yaml;
  return path;
}
}  // namespace

TEST(Session, TheWorkerPolicyCanBeSwitchedOffAgainstTheConfig)
{
  // C4: with workers.policy true in the medium config (the shipped default since the closing runs), a session asked
  // for none runs without it (the baselines, the comparison with and without); one that says nothing follows the
  // config; one asked for it has it whatever the config says (here a copy of the shipped config with the policy off)
  const std::string off = medium_config_with("workers_off.yaml", "\n  policy: true", "\n  policy: false");
  const auto policy_on = [](const std::string & medium_config, std::optional<bool> asked) {
    auto c = ideal();
    c.medium_config = medium_config;
    c.worker_policy = asked;
    mmc::Session s(c);
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    return s.summary().contains("worker_policy");
  };
  EXPECT_TRUE(policy_on("", std::nullopt));  // the shipped default
  EXPECT_FALSE(policy_on("", false));
  EXPECT_TRUE(policy_on("", true));
  EXPECT_FALSE(policy_on(off, std::nullopt));
  EXPECT_TRUE(policy_on(off, true));
}

// ---- The back-off amendment (docs/superpowers/specs/2026-12-09-phase5c-back-off-amendment.md) ----
namespace
{
// The cut-in through the lidar with a worker who gives way, seed 13 (one of the closing runs' six standstills): the
// worker stops 0.10 m off the robot's front corner before the lidar has it, and its block covers the robot's footprint.
WorkerRun perceived_cut_in(const std::string & medium_config, int seed = 13)
{
  auto c = worker_cell(true);
  c.lidar = true;
  c.perception = mmc::PerceptionCondition::Perceived;
  c.medium_config = medium_config;
  mmc::Session s(c);
  s.reset("v2_worker_cuts_in_nav", "", std::nullopt, seed);
  WorkerRun r;
  run_until(s, 100.0, r.events);
  r.summary = s.summary();
  return r;
}

// The same run watched tick by tick while it backs off (the amendment's review: what the plant did, not what the
// stepper says it sent). `cancel_after_s` >= 0: the goal is canceled that long after the back-off began.
struct BackoffTrace : WorkerRun
{
  double stood_m = std::numeric_limits<double>::quiet_NaN();  // the true clearance when the back-off began
  double nearest_m = std::numeric_limits<double>::infinity();  // its smallest value while the robot backed off
  double turned_rad = 0.0;  // the first joint's measured travel over the back-off
  int ticks = 0;            // of the back-off
  int together = 0;         // of them: the base moved while the arm's reference did
};
BackoffTrace traced_cut_in(int seed, double cancel_after_s = -1.0)
{
  auto c = worker_cell(true);
  c.lidar = true;
  c.perception = mmc::PerceptionCondition::Perceived;
  mmc::Session s(c);
  s.reset("v2_worker_cuts_in_nav", "", std::nullopt, seed);
  BackoffTrace r;
  bool ended = false, backing = false, canceled = false;
  int idle = 0;
  double q_from = 0.0, began = 0.0, stop_at = 100.0;
  while (s.time() < stop_at && !ended && idle < 3) {
    idle = s.advance() ? 0 : idle + 1;
    for (auto & e : s.take_events()) {
      const std::string name = e.at("event");
      ended |= name == "goal_reached" || name == "failed" || name == "timeout";
      if (name == "worker_backoff_start") {
        backing = true;
        began = s.time();
        q_from = s.plant().measured()(3);
        r.stood_m = s.plant().true_min_clearance().value_or(r.stood_m);
      } else if (name == "worker_backoff") {
        backing = false;
        r.turned_rad = std::abs(s.plant().measured()(3) - q_from);
      }
      r.events.push_back(std::move(e));
    }
    if (backing) {
      ++r.ticks;
      r.nearest_m = std::min(r.nearest_m, s.plant().true_min_clearance().value_or(r.nearest_m));
      const mmm::Control & u = s.plant().executed();  // the base's measured velocity, the arm reference's
      r.together += std::abs(u(0)) > 0.005 && std::abs(u(2)) > 1e-4;
      if (cancel_after_s >= 0.0 && !canceled && s.time() >= began + cancel_after_s) {
        canceled = true;
        s.cancel_goal();
        stop_at = s.time() + 1.0;
      }
    }
  }
  r.summary = s.summary();
  return r;
}
}  // namespace

TEST(Session, AWorkerWhoStopsInsideTheClearanceIsBackedAwayFrom)
{
  // B1-B4: after the 10 s the robot backs straight off until it has the room to turn, goes round the worker
  // and reaches. One back-off, within the cap, not begun before the wait's end; no contact; never nearer to the worker
  // than it stood when it began (the true clearance, to 2 mm); no "blocked" (a route was found). Before: the robot
  // stood to the deadline (the test below)
  const BackoffTrace r = traced_cut_in(13);
  EXPECT_EQ(r.count("worker_backoff_start"), 1);
  EXPECT_GE(r.first("worker_backoff_start"), r.summary.at("worker_policy").at("first_block_s").get<double>() + 10.0 - 0.05);
  EXPECT_LT(r.stood_m, 0.15);
  EXPECT_GE(r.nearest_m, r.stood_m - 0.002);
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 1) << p.dump();
  EXPECT_GT(p.at("backoff_m").get<double>(), 0.2) << p.dump();
  EXPECT_LE(p.at("backoff_m").get<double>(), 0.6 + 0.02) << p.dump();
  EXPECT_EQ(r.count("worker_backoff"), 1);
  EXPECT_GE(r.first("worker_backoff"), p.at("first_block_s").get<double>() + 10.0 - 0.05);
  EXPECT_EQ(r.count("goal_reached"), 1) << (r.events.empty() ? std::string("no event") : r.events.back().dump());
  EXPECT_EQ(r.count("blocked"), 0);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  EXPECT_EQ(r.summary.at("plant_substep_contacts").get<long>(), 0);
  EXPECT_GE(r.summary.at("worker_stats").front().at("min_robot_m").get<double>(), 0.09);
}

TEST(Session, APanelInTheWayOfTheBackOffIsSwungAwayFirst)
{
  // B6-B10, seed 5 (one of the four standstills the straight back-off does not resolve: the arm holds the panel askew
  // beside the worker, and backing straight would take it past a lidar cell of theirs at 0.06 m). The arm's first
  // joint turns the panel away, the robot backs off, goes round the worker and reaches. No contact, never nearer to
  // the worker than it stood (the true clearance, to 2 mm), the swing within its limit and on record. The review's
  // I-2, on the realistic plant: the base does not move while the arm's reference does, and the swing on record is
  // what the joint turned (to its tracking error). Mutant: the arm at rest as soon as the stepper's swing ends (the
  // base backs while the arm's braking hold still runs)
  const BackoffTrace r = traced_cut_in(5);
  EXPECT_EQ(r.count("worker_backoff_start"), 1);
  EXPECT_GT(r.ticks, 100);
  EXPECT_EQ(r.together, 0);
  EXPECT_LT(r.stood_m, 0.15);
  EXPECT_GE(r.nearest_m, r.stood_m - 0.002);
  EXPECT_NEAR(r.summary.at("worker_policy").at("backoff_swing_rad").get<double>(), r.turned_rad, 0.01);
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 1) << p.dump();
  EXPECT_GT(p.at("backoff_swing_rad").get<double>(), 0.02) << p.dump();
  EXPECT_LE(p.at("backoff_swing_rad").get<double>(), 0.3 + 1e-6) << p.dump();
  EXPECT_LE(p.at("backoff_m").get<double>(), 0.6 + 0.02) << p.dump();
  ASSERT_EQ(r.count("worker_backoff"), 1);
  for (const json & e : r.events)
    if (e.value("event", "") == "worker_backoff") EXPECT_NEAR(e.at("swung").get<double>(), p.at("backoff_swing_rad").get<double>(), 1e-9);
  EXPECT_EQ(r.count("goal_reached"), 1) << (r.events.empty() ? std::string("no event") : r.events.back().dump());
  EXPECT_EQ(r.count("blocked"), 0);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
  EXPECT_EQ(r.summary.at("plant_substep_contacts").get<long>(), 0);
  EXPECT_GE(r.summary.at("worker_stats").front().at("min_robot_m").get<double>(), 0.09);
}

TEST(Session, AGoalThatEndsInABackOffLeavesItOnRecord)
{
  // the review's M-3: the goal is canceled a second into the back-off. The back-off ends with it and is on record
  // (before: no event and nothing counted, the robot's backing unexplained in the log)
  const BackoffTrace r = traced_cut_in(13, 1.0);
  ASSERT_EQ(r.count("worker_backoff_start"), 1);
  ASSERT_EQ(r.count("worker_backoff"), 1);
  for (const json & e : r.events)
    if (e.value("event", "") == "worker_backoff") {
      EXPECT_EQ(e.at("why").get<std::string>(), "goal");
      EXPECT_GT(e.at("m").get<double>(), 0.02);
    }
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 1) << p.dump();
  EXPECT_GT(p.at("backoff_m").get<double>(), 0.02) << p.dump();
  EXPECT_EQ(r.count("blocked"), 0);
}

TEST(Session, WithoutTheSwingThePanelInTheWayLeavesTheRobotStanding)
{
  // backoff_swing_rad: 0 is the straight back-off alone: on seed 5 it is refused before the robot moves, "blocked"
  const WorkerRun r = perceived_cut_in(medium_config_with("swing_off.yaml", "\n  backoff_swing_rad: 0.3", "\n  backoff_swing_rad: 0.0"), 5);
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 0) << p.dump();
  EXPECT_DOUBLE_EQ(p.at("backoff_swing_rad").get<double>(), 0.0);
  EXPECT_EQ(r.count("worker_backoff"), 1);
  EXPECT_EQ(r.count("blocked"), 1);
  EXPECT_EQ(r.count("goal_reached"), 0);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
}

TEST(Session, WithoutTheBackOffTheRobotStandsInsideTheClearance)
{
  // backoff_m: 0 is Phase 5C as merged: the robot stands, reports "blocked" once and the goal ends at its deadline
  const WorkerRun r = perceived_cut_in(medium_config_with("backoff_off.yaml", "\n  backoff_m: 0.6", "\n  backoff_m: 0.0"));
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 0) << p.dump();
  EXPECT_EQ(r.count("worker_backoff"), 0);
  EXPECT_EQ(r.count("blocked"), 1);
  EXPECT_EQ(r.count("goal_reached"), 0);
  EXPECT_EQ(r.count("timeout"), 1);
  EXPECT_EQ(r.summary.at("plant_contacts").get<long>(), 0);
}

TEST(Session, AWorkerOutsideTheClearanceIsNotBackedAwayFrom)
{
  // B1: the hallway worker who stays stands 2.3 m from the waiting robot: "blocked" as before, no back-off
  const WorkerRun r = run_worker_goal("v2_worker_hallway_stays_nav", 80.0);
  const json & p = r.summary.at("worker_policy");
  EXPECT_EQ(p.at("backoffs").get<long>(), 0) << p.dump();
  EXPECT_DOUBLE_EQ(p.at("backoff_m").get<double>(), 0.0);
  EXPECT_EQ(p.at("blocked_events").get<long>(), 1);
}

TEST(Session, AGoalThatEndsLeavesNoWorkerBlockBehind)
{
  // I1 (anti-goal 4): the goal waiting behind the hallway's worker is canceled. Its block leaves the route map with
  // it (before: the ended goal's route went on making the block, so a later destination near the worker was refused
  // as occupied for as long as the worker stood there)
  auto c = worker_cell(true);
  c.auto_goal = false;
  mmc::Session s(c);
  s.reset("v2_worker_hallway_stays_nav", "", std::nullopt, 1);
  s.set_goal({7.825, 15.2, 1.570796});
  std::vector<json> events;
  while (s.worker_blocks().empty() && s.time() < 100.0) run_until(s, s.time() + 0.5, events);
  ASSERT_FALSE(s.worker_blocks().empty());
  run_until(s, s.time() + 2.0, events);
  s.cancel_goal();
  run_until(s, s.time() + 1.0, events);
  EXPECT_TRUE(s.worker_blocks().empty());
}

TEST(Session, ANewGoalAwayFromTheWorkerIsNotHeldBack)
{
  // I1: waiting behind the hallway's worker, the robot is sent back down corridor C1, away from the worker. The new
  // goal's route is none of the worker's business: taken as soon as it is found, and no block is left (before: the
  // old goal's route went on blocking, and the new route was judged against what was left of the old one)
  auto c = worker_cell(true);
  c.auto_goal = false;
  mmc::Session s(c);
  s.reset("v2_worker_hallway_stays_nav", "", std::nullopt, 1);
  s.set_goal({7.825, 15.2, 1.570796});
  std::vector<json> events;
  while (s.worker_blocks().empty() && s.time() < 100.0) run_until(s, s.time() + 0.5, events);
  ASSERT_FALSE(s.worker_blocks().empty());
  run_until(s, s.time() + 3.0, events);
  events.clear();
  s.set_goal({5.275, 7.0, -1.570796});
  const double asked = s.time();
  run_until(s, asked + 6.0, events);
  const auto count = [&](const std::string & name) {
    return std::count_if(events.begin(), events.end(), [&](const json & e) { return e.at("event") == name; });
  };
  EXPECT_EQ(count("goal_accepted"), 1);
  EXPECT_GE(count("route_accepted"), 1);
  EXPECT_EQ(count("failed"), 0);
  EXPECT_TRUE(s.worker_blocks().empty());
}

// Spec 3 Task 2: the seed's start perturbation as a function, shared by the session and the ROS bridge, so B1-B4
// through the bridge and B5/F2 in process start from the same pose for the same seed.
TEST(PerturbedStart, IsTheSeedsMillimetreAndMilliradian)
{
  mobile_manipulator_mpc::State start = mobile_manipulator_mpc::State::Zero();
  start.tail<6>() << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6;
  const auto a = mmc::perturbed_start(start, 7, true, 0.0);
  EXPECT_LE(a.perturbation.cwiseAbs().maxCoeff(), 1e-3);
  EXPECT_GT(a.perturbation.cwiseAbs().maxCoeff(), 0.0);
  EXPECT_EQ(Eigen::Vector3d(a.start.head<3>()), a.perturbation);
  EXPECT_EQ(a.start.tail<6>(), start.tail<6>());
  EXPECT_EQ(mmc::perturbed_start(start, 7, true, 0.0).start, a.start);
  EXPECT_NE(mmc::perturbed_start(start, 8, true, 0.0).start, a.start);
}

TEST(PerturbedStart, TheNudgeComesAfterThePerturbation)
{
  const mobile_manipulator_mpc::State start = mobile_manipulator_mpc::State::Zero();
  const auto plain = mmc::perturbed_start(start, 7, false, 0.2);
  EXPECT_EQ(plain.perturbation, Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(plain.start(2), 0.2);
  const auto both = mmc::perturbed_start(start, 7, true, 0.2);
  EXPECT_DOUBLE_EQ(both.start(2), both.perturbation(2) + 0.2);
}
