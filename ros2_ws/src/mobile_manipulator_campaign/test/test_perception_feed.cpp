// Perception plan Task 4: the feed from the perception to the planners' world.
#include <gtest/gtest.h>

#include <stdexcept>

#include "mobile_manipulator_campaign/perception_feed.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mper = mobile_manipulator_perception;
namespace mr = mobile_manipulator_routing;
using Eigen::Vector3d;

namespace
{
mper::PerceptionUpdate update(double t, std::vector<std::string> names)
{
  mper::PerceptionUpdate u;
  u.t_scan_end = t;
  double x = 3.0;
  for (auto & name : names) {
    u.boxes.push_back({std::move(name), {Vector3d(x, -0.2, 0.0), Vector3d(x + 0.4, 0.2, 1.0)}});
    x += 1.0;
  }
  return u;
}
std::vector<std::string> perceived(const mmm::World & world)
{
  std::vector<std::string> names;
  for (const auto & box : world.statics()) names.push_back(box.name);
  return names;
}
mmm::World with_wall()
{
  mmm::World world;
  world.set_static({mobile_manipulator_navigation::Box{"wall", Vector3d(9.0, 0.0, 1.0), Vector3d(0.2, 4.0, 2.0), 0.0}});
  return world;
}
}  // namespace

TEST(PerceptionFeed, AppliesOnlyAfterTheLatency)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(update(2.0, {"perceived/1"}));
  feed.apply(world, 2.08);
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall"}));
  EXPECT_EQ(feed.applied(), 0u);
  EXPECT_DOUBLE_EQ(feed.applied_scan_end(), -1.0);
  feed.apply(world, 2.10);
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall", "perceived/1"}));
  EXPECT_EQ(feed.applied(), 1u);
  EXPECT_DOUBLE_EQ(feed.applied_scan_end(), 2.0);
  // the box is the update's, as an obstacle box: centre and full size
  const auto & box = world.statics()[1];
  EXPECT_LT((box.pose.translation() - Vector3d(3.2, 0.0, 0.5)).norm(), 1e-12);
  EXPECT_LT((box.size - Vector3d(0.4, 0.4, 1.0)).norm(), 1e-12);
  EXPECT_TRUE(box.pose.linear().isIdentity());
}

TEST(PerceptionFeed, ReplacesThePerceivedSet)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(update(2.0, {"perceived/1", "perceived/2"}));
  feed.apply(world, 2.2);
  ASSERT_EQ(perceived(world).size(), 3u);
  feed.push(update(2.1, {"perceived/2"}));
  feed.apply(world, 2.2);
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall", "perceived/2"}));
  feed.push(update(2.2, {}));  // everything cleared
  feed.apply(world, 2.3);
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall"}));
}

TEST(PerceptionFeed, TheLatestDueUpdateWins)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(update(2.0, {"perceived/1"}));
  feed.push(update(2.1, {"perceived/2"}));
  feed.push(update(2.2, {"perceived/3"}));
  feed.apply(world, 2.25);  // 2.0 and 2.1 are due, 2.2 is not
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall", "perceived/2"}));
  EXPECT_EQ(feed.applied(), 2u);
  feed.apply(world, 2.30);
  EXPECT_EQ(perceived(world), (std::vector<std::string>{"wall", "perceived/3"}));
}

TEST(PerceptionFeed, AFreshWorldGetsWhatThePlannersHave)
{
  // each goal's executor starts from the known world: the next cycle's apply restores the perceived boxes
  mmc::PerceptionFeed feed(0.1);
  mmm::World first = with_wall();
  feed.push(update(2.0, {"perceived/1"}));
  feed.apply(first, 2.5);
  mmm::World next = with_wall();
  feed.apply(next, 2.52);  // nothing new is due
  EXPECT_EQ(perceived(next), (std::vector<std::string>{"wall", "perceived/1"}));
  EXPECT_EQ(feed.applied(), 1u);
}

TEST(PerceptionFeed, TheRouteLayerOfTheLatestDueUpdateOnce)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  auto a = update(2.0, {"perceived/1"}), b = update(2.5, {"perceived/1"}), c = update(2.6, {"perceived/1"});
  a.route = std::vector<mr::Cell>(4, mr::Cell::Free);
  b.route = std::vector<mr::Cell>(4, mr::Cell::Occupied);
  feed.push(a);
  EXPECT_FALSE(feed.take_route().has_value());  // not due yet
  feed.apply(world, 2.2);
  feed.push(b);
  feed.push(c);  // an update without a route layer keeps the pending one
  feed.apply(world, 2.8);
  const auto route = feed.take_route();
  ASSERT_TRUE(route.has_value());
  EXPECT_EQ((*route)[0], mr::Cell::Occupied);  // b's: the latest due
  EXPECT_FALSE(feed.take_route().has_value());
}

TEST(PerceptionFeed, RefusesWhatDoesNotEndLaterAndResets)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(update(2.0, {"perceived/1"}));
  EXPECT_THROW(feed.push(update(2.0, {"perceived/1"})), std::invalid_argument);
  EXPECT_THROW(feed.push(update(1.5, {"perceived/1"})), std::invalid_argument);
  feed.apply(world, 3.0);
  feed.reset();
  EXPECT_TRUE(feed.boxes().empty());
  EXPECT_EQ(feed.applied(), 0u);
  mmm::World fresh = with_wall();
  feed.apply(fresh, 3.0);
  EXPECT_EQ(perceived(fresh), (std::vector<std::string>{"wall"}));
  feed.push(update(0.5, {"perceived/9"}));  // a reset feed starts its clock again
  EXPECT_THROW(mmc::PerceptionFeed(-0.1), std::invalid_argument);
}

// plan Task 9: the tracks reach the planners' world as movers
namespace
{
mper::PerceptionUpdate with_track(double t, const std::string & name, const Vector3d & center, const Vector3d & velocity)
{
  mper::PerceptionUpdate u = update(t, {});
  mper::Track track;
  track.name = name;
  track.center = center;
  track.size = Vector3d(0.5, 0.5, 1.8);
  track.velocity = velocity;
  track.stamp = t;
  u.tracks.push_back(track);
  return u;
}
const mmm::ObstacleBox * mover(const std::vector<mmm::ObstacleBox> & movers, const std::string & name)
{
  for (const auto & m : movers)
    if (m.name == name) return &m;
  return nullptr;
}
}  // namespace

TEST(PerceptionFeed, TracksBecomeMoversWithTheirVelocity)
{
  // a track applied after the latency is a mover of the planners' world, predicted from its stamp by its own velocity
  // (not differenced from samples). Mutant: the track left out
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(with_track(2.0, "track/3", Vector3d(3.0, -1.0, 0.9), Vector3d(0.0, 0.8, 0.0)));
  feed.apply(world, 2.1);
  const auto movers = world.movers_at(0.5, 2.1);
  const auto * m = mover(movers, "track/3");
  ASSERT_NE(m, nullptr);
  EXPECT_LT((m->pose.translation() - Vector3d(3.0, -1.0 + 0.8 * 0.6, 0.9)).norm(), 1e-9);
  EXPECT_LT((m->size - Vector3d(0.5, 0.5, 1.8)).norm(), 1e-12);
  EXPECT_EQ(feed.tracks().size(), 1u);
}

TEST(PerceptionFeed, EndedTracksAreRemoved)
{
  // the next update no longer has the track: it leaves the world at once (not after the movers' staleness). Mutant:
  // the ended track kept
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  feed.push(with_track(2.0, "track/3", Vector3d(3.0, -1.0, 0.9), Vector3d(0.0, 0.8, 0.0)));
  feed.apply(world, 2.1);
  feed.push(update(2.1, {}));
  feed.apply(world, 2.2);
  EXPECT_EQ(mover(world.movers_at(0.0, 2.2), "track/3"), nullptr);
  EXPECT_TRUE(feed.tracks().empty());
}

// Phase 5C Task 2 (design G7): the workers perception found standing reach the planners' world as annotations, at the
// latency like the boxes; a later update without them clears them; a fresh world gets them; reset forgets them.
TEST(PerceptionFeed, AppliesStandingAtLatency)
{
  mmc::PerceptionFeed feed(0.1);
  mmm::World world = with_wall();
  auto u = update(2.0, {"perceived/1"});
  u.standing.push_back({"stood/1", Vector3d(3.2, 0.0, 0.9), Vector3d(0.5, 0.5, 1.8), 0.1});
  feed.push(std::move(u));
  feed.apply(world, 2.08);
  EXPECT_TRUE(world.standing_workers().empty());
  feed.apply(world, 2.10);
  ASSERT_EQ(world.standing_workers().size(), 1u);
  EXPECT_EQ(world.standing_workers().front().name, "stood/1");
  EXPECT_LT((world.standing_workers().front().center - Vector3d(3.2, 0.0, 0.9)).norm(), 1e-12);
  EXPECT_LT((world.standing_workers().front().size - Vector3d(0.5, 0.5, 1.8)).norm(), 1e-12);
  EXPECT_DOUBLE_EQ(world.standing_workers().front().since, 0.1);
  EXPECT_EQ(world.movers_at(0.0, 2.1).size(), 0u);  // an annotation, not a mover
  mmm::World fresh = with_wall();  // a new goal's executor
  feed.apply(fresh, 2.12);
  EXPECT_EQ(fresh.standing_workers().size(), 1u);
  feed.push(update(2.1, {"perceived/1"}));  // it walked off: the next update has none
  feed.apply(world, 2.2);
  EXPECT_TRUE(world.standing_workers().empty());
  auto again = update(2.2, {});
  again.standing.push_back({"stood/2", Vector3d(4.0, 0.0, 0.9), Vector3d(0.5, 0.5, 1.8), 2.0});
  feed.push(std::move(again));
  feed.apply(world, 2.3);
  EXPECT_EQ(world.standing_workers().size(), 1u);
  feed.reset();
  feed.apply(world, 2.4);
  EXPECT_TRUE(world.standing_workers().empty());
}
