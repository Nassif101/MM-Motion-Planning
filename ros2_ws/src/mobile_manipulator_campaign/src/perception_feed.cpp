#include "mobile_manipulator_campaign/perception_feed.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mobile_manipulator_campaign
{
namespace mper = mobile_manipulator_perception;
namespace mmm = mobile_manipulator_mpc;

PerceptionFeed::PerceptionFeed(double latency_s) : latency_(latency_s)
{
  if (!std::isfinite(latency_) || latency_ < 0.0) throw std::invalid_argument("PerceptionFeed: latency >= 0");
}

void PerceptionFeed::push(mper::PerceptionUpdate update)
{
  if (any_pushed_ && !(update.t_scan_end > last_pushed_))
    throw std::invalid_argument("PerceptionFeed: an update that does not end after the last one");
  any_pushed_ = true;
  last_pushed_ = update.t_scan_end;
  pending_.push_back(std::move(update));
}

void PerceptionFeed::apply(mmm::World & world, double t)
{
  // 1e-9: a scan end and a latency that sum to the cycle's time in decimal must not miss it by rounding
  while (!pending_.empty() && pending_.front().t_scan_end + latency_ <= t + 1e-9) {
    mper::PerceptionUpdate & update = pending_.front();
    for (const mper::Track & old : tracks_) {
      const bool kept = std::any_of(update.tracks.begin(), update.tracks.end(),
                                    [&](const mper::Track & track) { return track.name == old.name; });
      if (!kept) ended_.push_back(old.name);
    }
    boxes_ = std::move(update.boxes);
    tracks_ = std::move(update.tracks);
    standing_ = std::move(update.standing);
    if (update.route) route_ = std::move(update.route);
    applied_scan_end_ = update.t_scan_end;
    ++applied_;
    pending_.pop_front();
  }
  std::vector<mmm::ObstacleBox> boxes;
  boxes.reserve(boxes_.size());
  for (const mper::PerceivedBox & box : boxes_) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = (box.box.lo + box.box.hi) / 2.0;
    boxes.push_back({box.name, pose, box.box.hi - box.box.lo});
  }
  world.set_perceived(std::move(boxes));
  for (const std::string & name : ended_) world.remove_mover(name);
  ended_.clear();
  for (const mper::Track & track : tracks_) world.update_track(track.name, track.center, 0.0, track.size, track.velocity, track.stamp);
  std::vector<mmm::StandingWorker> standing;  // phase 5C Task 2: annotations for the worker policy, never obstacles
  standing.reserve(standing_.size());
  for (const mper::StandingDetection & s : standing_) standing.push_back({s.name, s.center, s.size, s.since});
  world.set_standing_workers(std::move(standing));
}

std::optional<std::vector<mobile_manipulator_routing::Cell>> PerceptionFeed::take_route()
{
  auto route = std::move(route_);
  route_.reset();
  return route;
}

void PerceptionFeed::reset()
{
  pending_.clear();
  boxes_.clear();
  tracks_.clear();
  standing_.clear();
  ended_.clear();
  route_.reset();
  last_pushed_ = 0.0;
  applied_scan_end_ = -1.0;
  any_pushed_ = false;
  applied_ = 0;
}
}  // namespace mobile_manipulator_campaign
