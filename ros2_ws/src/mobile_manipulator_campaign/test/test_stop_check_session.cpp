// Perception plan Task 7: the stop check on every command. With SessionConfig::stop_check every command B5 proposes
// goes through mmm::StopCheck (the session's command guard); a refusal holds. Refusal episodes are recorded (events
// "stop_check", the summary's "stop_check"); with generated routes a refusal lasting 1 s by a static box reaching into
// the route band requests one re-plan (Amendment 1).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "mobile_manipulator_campaign/session.hpp"
#include "mobile_manipulator_navigation/known_world.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmn = mobile_manipulator_navigation;
namespace mmp = mobile_manipulator_plant;
using json = nlohmann::json;

namespace
{
// A generated-route cell on the realistic plant, its own destination submitted at reset
mmc::SessionConfig cell(bool stop_check, bool perceived = false)
{
  mmc::SessionConfig c;
  c.mode = mmp::PlantMode::Realistic;
  c.generated_routes = true;
  c.auto_goal = true;
  c.stop_check = stop_check;
  if (perceived) {
    c.perception = mmc::PerceptionCondition::Perceived;
    c.lidar = true;
  }
  c.worker_policy = false;  // the stop check as the perception phase qualified it, without Phase 5C's worker policy
  return c;
}
// Advances until the goal ends or `limit_s`; the events
std::vector<json> run(mmc::Session & s, double limit_s)
{
  std::vector<json> events;
  bool ended = false, more = true;
  while (s.time() < limit_s && !ended && more) {
    more = s.advance();  // false on the tick the goal ends: its events are taken first
    for (auto & e : s.take_events()) {
      const std::string name = e.at("event");
      ended |= name == "goal_reached" || name == "failed" || name == "timeout";
      events.push_back(std::move(e));
    }
  }
  return events;
}
long count(const std::vector<json> & events, const std::string & name)
{
  return std::count_if(events.begin(), events.end(), [&](const json & e) { return e.at("event") == name; });
}
}  // namespace

TEST(RouteBand, AStaticBoxReachingIntoItIsOneAReplanCanAvoid)
{
  // Amendment 1: a re-plan is requested only for a static box reaching into the route band (0.02-0.60 m); not for an
  // overhead box (a beam the arm passes under), a mover or a track, the floor or the robot itself. Mutants: any static
  // box; any obstacle at all
  mmm::World world;
  world.set_static({mmn::Box{"low", Eigen::Vector3d(2.0, 0.0, 0.25), Eigen::Vector3d(0.5, 0.5, 0.5), 0.0},
                    mmn::Box{"beam", Eigen::Vector3d(2.0, 2.0, 1.75), Eigen::Vector3d(4.0, 0.3, 0.3), 0.0},
                    mmn::Box{"tall", Eigen::Vector3d(-2.0, 0.0, 1.0), Eigen::Vector3d(0.5, 0.5, 2.0), 0.0}});
  EXPECT_TRUE(mmc::blocks_the_route_band(world, "low"));
  EXPECT_TRUE(mmc::blocks_the_route_band(world, "tall"));
  EXPECT_FALSE(mmc::blocks_the_route_band(world, "beam"));  // 1.6-1.9 m: overhead
  EXPECT_FALSE(mmc::blocks_the_route_band(world, "worker"));  // not a static box
  EXPECT_FALSE(mmc::blocks_the_route_band(world, "floor"));
  EXPECT_FALSE(mmc::blocks_the_route_band(world, "self"));
}

mmm::StopCheckResult verdict(bool ok, bool incident)
{
  mmm::StopCheckResult r;
  r.ok = ok;
  r.incident = incident;
  r.reason = incident ? (ok ? "intrusion" : "no_stopping_room") : (ok ? "" : "would_collide");
  return r;
}

TEST(StopCheckRecord, AnIncidentOnAnAllowedCycleIsRecorded)
{
  // Task 7 review I1: an intrusion at the present state is an incident also when the command passes (one that retreats)
  // or when the goal manager holds; neither is a hold of the check. Mutant: the record skips allowed cycles
  mmc::StopCheckRecord record;
  EXPECT_FALSE(record.note(1.0, verdict(true, false), false));
  EXPECT_TRUE(record.note(1.02, verdict(true, true), false));
  EXPECT_EQ(record.episodes, 1);
  EXPECT_EQ(record.incident_episodes, 1);
  EXPECT_EQ(record.incident_cycles, 1);
  EXPECT_EQ(record.holds, 0);
  EXPECT_FALSE(record.note(1.04, verdict(false, true), true));  // the same episode, now refused
  EXPECT_EQ(record.holds, 1);
  EXPECT_EQ(record.incident_cycles, 2);
}

TEST(StopCheckRecord, AGapWithoutChecksEndsAnEpisode)
{
  // review M1: an episode ends 0.5 s after its last flagged cycle whether or not a check ran in between (a goal-manager
  // hold, the time between goals); a refusal after the gap starts a new episode, whose re-plan waits its own 1 s.
  // Mutant: an episode ended only by an unflagged check
  mmc::StopCheckRecord record;
  EXPECT_TRUE(record.note(1.0, verdict(false, false), true));
  EXPECT_FALSE(record.note(1.4, verdict(false, false), true));  // within the gap: the same episode
  EXPECT_TRUE(record.note(3.0, verdict(false, false), true));   // no check between 1.4 and 3.0: a new one
  EXPECT_EQ(record.episodes, 2);
  EXPECT_FALSE(record.replan(3.0, true));
  EXPECT_TRUE(record.replan(4.0, true));
}

TEST(StopCheckRecord, OneReplanAnEpisodeAfterASecondForABoxInTheBand)
{
  // Amendment 1: a refused cycle requests the episode's one re-plan once the episode has lasted 1 s, and only for a
  // static box reaching into the route band. Mutants: a re-plan at every refused cycle; one before 1 s
  mmc::StopCheckRecord record;
  int requests = 0;
  for (int k = 0; k <= 75; ++k) {
    const double t = 2.0 + 0.02 * k;
    record.note(t, verdict(false, false), true);
    if (record.replan(t, k < 60 ? false : true)) {
      ++requests;
      EXPECT_GE(t - 2.0, 1.0 - 1e-9);
    }
  }
  EXPECT_EQ(requests, 1);
  EXPECT_TRUE(record.replan_pending);
}

TEST(Session, StopCheckOffLeavesTheRunUnchanged)
{
  // without the flag: no guard, no event, no summary block (the reference logs check that the frames are identical).
  // Mutant: the guard installed or the record kept whatever the flag
  mmc::Session s(cell(false));
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  const auto events = run(s, 10.0);
  EXPECT_EQ(count(events, "stop_check"), 0);
  EXPECT_FALSE(s.summary().contains("stop_check"));
}

TEST(Session, StopCheckOnPassesNormalDriving)
{
  // the given condition: the check must not block normal driving (a check that does is a bug, not a cost). The open
  // yard and the low beam (the arm lowers the panel under it): the goal reached, no refusal. Mutant: a check that
  // refuses a clear command (for example one that judges the robot against itself)
  for (const char * scenario : {"v2_open_yard_nav", "v2_low_beam_123_nav"}) {
    mmc::Session s(cell(true));
    s.reset(scenario, "", std::nullopt, 1);
    const auto events = run(s, 120.0);
    ASSERT_FALSE(events.empty()) << scenario;
    EXPECT_EQ(count(events, "goal_reached"), 1) << scenario;
    const json stats = s.summary().at("stop_check");
    EXPECT_GT(stats.at("checks").get<long>(), 100) << scenario;
    EXPECT_EQ(stats.at("episodes").get<long>(), 0) << scenario << ": " << stats.dump();
    EXPECT_EQ(stats.at("mover_comparisons").get<long>(), 0) << scenario << ": no mover, no comparison (Task 8, D4)";
    EXPECT_EQ(count(events, "stop_check"), 0) << scenario;
    EXPECT_EQ(s.summary().value("plant_contacts", -1), 0) << scenario;
    std::printf("%s: %ld checks, ms p50 %.2f p99 %.2f\n", scenario, stats.at("checks").get<long>(),
                stats.at("ms_p50").get<double>(), stats.at("ms_p99").get<double>());
  }
}

TEST(Session, StopCheckHoldsAndReplansWhenAKnownBoxIsInItsMargin)
{
  // the given door cell with the check's margin widened to 0.15 m (SessionConfig::stop_check_margin_m): passing the
  // door frame (a known box reaching into the route band) is refused, the robot holds, and once a refusal has lasted
  // 1 s one re-plan is requested (Amendment 1). Mutants: no re-plan; a re-plan at every refused cycle; one before 1 s
  mmc::SessionConfig c = cell(true);
  c.stop_check_margin_m = 0.15;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  const auto events = run(s, 60.0);
  const auto first = std::find_if(events.begin(), events.end(), [](const json & e) { return e.at("event") == "stop_check"; });
  ASSERT_NE(first, events.end()) << "no refusal at the door: nothing is tested";
  EXPECT_NE(first->at("obstacle").get<std::string>().find("DoorFrame"), std::string::npos) << first->dump();
  const auto replan = std::find_if(first, events.end(), [](const json & e) { return e.at("event") == "replan_requested"; });
  ASSERT_NE(replan, events.end()) << "no re-plan after the refusal";
  EXPECT_GE(replan->at("t").get<double>() - first->at("t").get<double>(), 1.0 - 1e-9);
  const json stats = s.summary().at("stop_check");
  EXPECT_EQ(stats.at("replans").get<long>(), count(events, "replan_requested"));
  EXPECT_LE(stats.at("replans").get<long>(), stats.at("episodes").get<long>());
  EXPECT_LE(stats.at("incident_episodes").get<long>(), stats.at("episodes").get<long>());
  EXPECT_LE(stats.at("incident_cycles").get<long>(), stats.at("holds").get<long>());
  EXPECT_GT(stats.at("holds").get<long>(), 50);
  EXPECT_EQ(s.summary().value("plant_contacts", -1), 0);
  EXPECT_EQ(s.plant().plant().substep_contacts(), 0);
}

TEST(Session, StopCheckDoesNotReplanForWhatARouteCannotAvoid)
{
  // the check's margin widened to 0.30 m: the robot's own panel is 0.16 m from its wrist, so every moving command is
  // refused from the start, with no room ("self/<link>"); a re-plan cannot route around the robot itself, so none is
  // requested (Amendment 1). Mutant: any blocking obstacle requesting the re-plan
  mmc::SessionConfig c = cell(true);
  c.stop_check_margin_m = 0.30;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  const auto events = run(s, 5.0);
  const auto first = std::find_if(events.begin(), events.end(), [](const json & e) { return e.at("event") == "stop_check"; });
  ASSERT_NE(first, events.end());
  EXPECT_EQ(first->at("obstacle").get<std::string>().rfind("self/", 0), 0u) << first->at("obstacle");
  EXPECT_TRUE(first->at("incident").get<bool>());
  EXPECT_EQ(count(events, "replan_requested"), 0);
  EXPECT_EQ(s.summary().at("stop_check").at("replans").get<long>(), 0);
  const json stats = s.summary().at("stop_check");
  EXPECT_EQ(stats.at("episodes").get<long>(), 1);  // one episode, never allowed
  // an incident from its start: one episode with an incident, every refused cycle an incident cycle. Mutant: the
  // incident cycles counted as episodes
  EXPECT_EQ(stats.at("incident_episodes").get<long>(), 1);
  EXPECT_EQ(stats.at("incident_cycles").get<long>(), stats.at("holds").get<long>());
  EXPECT_GT(stats.at("holds").get<long>(), 100);
}

TEST(Session, TheCheckFollowsB5sAdaptedTurnMap)
{
  // perception checkpoint 2 (review I4): B5 adapts its turn gain online (tracking_adaptation, the sessions' default)
  // where the robot turns; the check sweeps each command through B5's model of the cycle, not the reset's. Door then
  // beam turns early (its seed 1 adapted to -0.28 in the I4 measurement). Mutant: the guard leaving the check's map at
  // the reset's
  mmc::Session s(cell(true));
  s.reset("v2_door_then_beam_nav", "", std::nullopt, 1);
  ASSERT_NE(s.stop_check(), nullptr);
  const double reset = s.stop_check_config().tracking.turn_delta_inf;
  EXPECT_EQ(s.stop_check()->config().tracking.turn_delta_inf, reset);
  while (s.time() < 40.0 && s.stop_check()->config().tracking.turn_delta_inf == reset) {
    s.advance();
    s.take_events();
  }
  EXPECT_NE(s.stop_check()->config().tracking.turn_delta_inf, reset) << "B5's estimate moved: the check follows it";
  EXPECT_LE(std::abs(s.stop_check()->config().tracking.turn_delta_inf), 0.5);
}

TEST(Session, ALateBoxOnTheRouteIsHeldBeforeTheCheckActs)
{
  // perceived, the robot at its cruise: a box (0.6 x 0.6 x 1.8 m) placed on its heading where it is confirmed (about
  // 2.2 s later) with the stopping distance and 0.25 m to spare, and with 0.02 m. On the tick of its export the route
  // layer invalidates the route and the robot holds while it re-plans; the check, which also checks those holds (review
  // I2), finds room in each: no incident, no contact. (A box the route layer cannot see, overhead in the panel's shadow,
  // is a perception limit: Task 10 counts it.)
  for (const double spare : {0.25, 0.02}) {
    mmc::Session s(cell(true, true));
    s.reset("v2_open_yard_nav", "", std::nullopt, 1);
    while (s.time() < 8.0) {
      s.advance();
      s.take_events();
    }
    const auto & p = s.plant().plant().true_state();
    const double d = p.v * 2.2 + 0.08 + spare, front = 0.55;  // detection at the speed, the braking, the spare
    const Eigen::Vector2d centre = Eigen::Vector2d(p.base.x, p.base.y) +
      Eigen::Rotation2Dd(p.base.yaw) * Eigen::Vector2d(front + d + 0.3, 0.0);
    s.move_body("reserved/0", {centre.x(), centre.y(), 0.9}, p.base.yaw);
    const double placed = s.time();
    const auto events = run(s, placed + 10.0);
    EXPECT_GE(count(events, "route_invalidated"), 1) << spare;
    const json stats = s.summary().at("stop_check");
    EXPECT_EQ(stats.at("incident_episodes").get<long>(), 0) << spare;
    // every cycle is checked: B5's commands by the guard, the goal manager's holds while it re-plans by the hold
    // observer (review I2). Mutant: holds not checked
    EXPECT_EQ(stats.at("checks").get<long>(), std::lround(s.time() / 0.02)) << spare;
    EXPECT_EQ(s.summary().value("plant_contacts", -1), 0) << spare;
    EXPECT_EQ(s.plant().plant().substep_contacts(), 0) << spare;
  }
}

TEST(Session, ALateBoxWithoutStoppingRoomIsAnIncident)
{
  // review I1, I2 and Amendment 1's case without room: the same box placed 0.12 m inside the stopping distance at its
  // confirmation. On the tick of its export the check refuses B5's command (no stopping room); the robot cannot stop
  // short of it and strikes it, and while it is held against the box the check records the intrusion on the cycles it
  // does not refuse (the goal manager's hold, B5's idle commands) as incident cycles. Mutant: the record skips the
  // cycles the check allows (incident cycles = holds). (Placed closer, the box is struck before it is confirmed, and
  // the self-filter's 0.10 m around the robot keeps the part it touches out of the layer: recorded at checkpoint 2.)
  mmc::Session s(cell(true, true));
  s.reset("v2_open_yard_nav", "", std::nullopt, 1);
  while (s.time() < 8.0) {
    s.advance();
    s.take_events();
  }
  const auto & p = s.plant().plant().true_state();
  const double d = p.v * 2.2 + 0.08 - 0.12, front = 0.55;
  const Eigen::Vector2d centre = Eigen::Vector2d(p.base.x, p.base.y) +
    Eigen::Rotation2Dd(p.base.yaw) * Eigen::Vector2d(front + d + 0.3, 0.0);
  s.move_body("reserved/0", {centre.x(), centre.y(), 0.9}, p.base.yaw);
  for (const double until = s.time() + 4.0; s.time() < until;) {  // past the goal's end: the robot is still braking
    s.advance();
    s.take_events();
  }
  const json stats = s.summary().at("stop_check");
  EXPECT_GE(stats.at("incident_episodes").get<long>(), 1) << stats.dump();
  EXPECT_GT(stats.at("incident_cycles").get<long>(), stats.at("holds").get<long>()) << stats.dump();
  EXPECT_EQ(stats.at("checks").get<long>(), std::lround(s.time() / 0.02)) << "every cycle is checked";
}

// Campaign revision Task 11 (design 5.7: B5 alone on generated routes "as for F2"; review M5): the reduced hierarchy
// under the stop check and under the perceived condition.
TEST(Session, B5AloneUnderTheStopCheckDrivesAsWithoutIt)
{
  // StopCheckOnPassesNormalDriving without the medium layer: the check guards B5's own command on every cycle and
  // refuses none of them in the open yard and through the 1.05 m door. Mutants: a guard installed only with the medium
  // layer (no checks); a check that refuses a clear command
  for (const char * scenario : {"v2_open_yard_nav", "v2_door_105_nav"}) {
    mmc::SessionConfig c = cell(true);
    c.medium = false;
    mmc::Session s(c);
    s.reset(scenario, "", std::nullopt, 1);
    const auto events = run(s, 150.0);
    EXPECT_EQ(count(events, "goal_reached"), 1) << scenario;
    const json summary = s.summary();
    EXPECT_EQ(summary.at("kind"), "b5") << scenario;
    const json stats = summary.at("stop_check");
    EXPECT_EQ(stats.at("checks").get<long>(), std::lround(s.time() / 0.02)) << scenario << ": every cycle is checked";
    EXPECT_EQ(stats.at("episodes").get<long>(), 0) << scenario << ": " << stats.dump();
    EXPECT_EQ(summary.value("plant_contacts", -1), 0) << scenario;
  }
}

TEST(Session, B5AloneHoldsAndReplansWhenAKnownBoxIsInTheChecksMargin)
{
  // Both whole-branch reviews: an episode against an obstacle without the medium layer. StopCheckHoldsAndReplans...
  // for B5 alone, with the margin widened to 0.13 m: under the 0.1498 m between B5 alone's panel and its wrist at this
  // door (at 0.15 m the check refuses that pair of the robot with itself, which no re-plan avoids: Task 11) and over
  // the 0.113 m B5 alone keeps from the door's frame. The frame is refused, the robot holds, one re-plan is asked for
  // after 1 s, and the session goes on without the medium layer. Mutants: the hold or the re-plan reaching the
  // medium layer only
  mmc::SessionConfig c = cell(true);
  c.medium = false;
  c.stop_check_margin_m = 0.13;
  mmc::Session s(c);
  s.reset("v2_door_105_nav", "", std::nullopt, 1);
  const auto events = run(s, 60.0);
  const auto first = std::find_if(events.begin(), events.end(), [](const json & e) { return e.at("event") == "stop_check"; });
  ASSERT_NE(first, events.end()) << "no refusal at the door: nothing is tested";
  EXPECT_NE(first->at("obstacle").get<std::string>().rfind("self/", 0), 0u) << first->dump();
  const auto replan = std::find_if(first, events.end(), [](const json & e) { return e.at("event") == "replan_requested"; });
  ASSERT_NE(replan, events.end()) << "no re-plan after the refusal";
  EXPECT_GE(replan->at("t").get<double>() - first->at("t").get<double>(), 1.0 - 1e-9);
  const json summary = s.summary();
  EXPECT_EQ(summary.at("kind"), "b5");
  const json stats = summary.at("stop_check");
  EXPECT_EQ(stats.at("replans").get<long>(), count(events, "replan_requested"));
  EXPECT_LE(stats.at("replans").get<long>(), stats.at("episodes").get<long>());
  EXPECT_GT(stats.at("holds").get<long>(), 50);
  EXPECT_EQ(summary.value("plant_contacts", -1), 0);
  EXPECT_EQ(s.plant().plant().substep_contacts(), 0);
}

TEST(Session, B5AloneReplansAroundABoxItPerceives)
{
  // the pallet no layer was told of, on the route: the lidar's layer learns it, the route through it is given up and
  // B5 alone follows the new one to the goal. Mutant: the perceived layer or its re-plan reaching the medium layer only
  mmc::SessionConfig c = cell(true, true);
  c.medium = false;
  mmc::Session s(c);
  s.reset("v2_unknown_pallet_nav", "", std::nullopt, 1);
  const auto events = run(s, 120.0);
  std::string names;
  for (const auto & e : events) names += e.at("event").get<std::string>() + " ";
  EXPECT_EQ(count(events, "goal_reached"), 1) << names;
  EXPECT_GE(count(events, "replan_requested"), 1) << names;
  const json summary = s.summary();
  EXPECT_EQ(summary.at("kind"), "b5");
  EXPECT_EQ(summary.value("plant_contacts", -1), 0) << names;
  // (second whole-branch review M7) the route through the pallet was given up, every cycle was checked, and nothing
  // was touched between two samples either
  EXPECT_GE(count(events, "route_invalidated"), 1) << names;
  EXPECT_EQ(summary.at("stop_check").at("checks").get<long>(), std::lround(s.time() / 0.02));
  EXPECT_EQ(s.plant().plant().substep_contacts(), 0);
}
