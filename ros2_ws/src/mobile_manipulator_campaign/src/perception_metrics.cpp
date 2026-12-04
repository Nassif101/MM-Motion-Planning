#include "mobile_manipulator_campaign/perception_metrics.hpp"

#include <algorithm>
#include <limits>
#include <cmath>
#include <stdexcept>

namespace mobile_manipulator_campaign
{
namespace
{
// The distance between two axis-aligned boxes (0 when they touch or overlap).
double gap(const Eigen::Vector3d & lo_a, const Eigen::Vector3d & hi_a, const Eigen::Vector3d & lo_b, const Eigen::Vector3d & hi_b)
{
  return (lo_a - hi_b).cwiseMax(lo_b - hi_a).cwiseMax(0.0).norm();
}
}  // namespace

PerceptionAudit::PerceptionAudit(std::vector<TrueObstacle> unknown, double tolerance_m)
: unknown_(std::move(unknown)), tolerance_(tolerance_m), seen_(unknown_.size())
{
  if (!std::isfinite(tolerance_) || tolerance_ < 0.0) throw std::invalid_argument("PerceptionAudit: tolerance >= 0");
}

void PerceptionAudit::on_scan(double t_scan_end, const ScanLabels & labels)
{
  for (std::size_t i = 0; i < unknown_.size(); ++i) {
    if (seen_[i].first_return || unknown_[i].geom < 0) continue;
    if (std::find(labels.geom.begin(), labels.geom.end(), unknown_[i].geom) != labels.geom.end()) seen_[i].first_return = t_scan_end;
  }
}

void PerceptionAudit::on_applied(double t, const std::vector<mobile_manipulator_perception::PerceivedBox> & boxes)
{
  // review I2: the boxes' reach and volume beyond the unknown obstacles (the obstacles do not overlap one another in
  // the scenarios, so the parts inside them add up)
  double total = 0.0, excess = 0.0;
  for (const auto & box : boxes) {
    const Eigen::Vector3d size = (box.box.hi - box.box.lo).cwiseMax(0.0);
    const double volume = size.prod();
    double inside = 0.0;
    for (const TrueObstacle & o : unknown_) {
      const Eigen::Vector3d lo = box.box.lo.cwiseMax(o.lo - Eigen::Vector3d::Constant(tolerance_));
      const Eigen::Vector3d hi = box.box.hi.cwiseMin(o.hi + Eigen::Vector3d::Constant(tolerance_));
      inside += (hi - lo).cwiseMax(0.0).prod();
    }
    total += volume;
    excess += std::max(volume - inside, 0.0);
    if (unknown_.empty()) continue;
    for (int corner = 0; corner < 8; ++corner) {
      const Eigen::Vector3d p((corner & 1) ? box.box.hi.x() : box.box.lo.x(), (corner & 2) ? box.box.hi.y() : box.box.lo.y(),
                              (corner & 4) ? box.box.hi.z() : box.box.lo.z());
      double nearest = std::numeric_limits<double>::infinity();
      for (const TrueObstacle & o : unknown_) nearest = std::min(nearest, (o.lo - p).cwiseMax(p - o.hi).cwiseMax(0.0).norm());
      overreach_max_ = std::max(overreach_max_, nearest);
    }
  }
  excess_m3_max_ = std::max(excess_m3_max_, excess);
  if (total > 0.0) excess_share_max_ = std::max(excess_share_max_, excess / total);
  for (const auto & box : boxes) {
    bool on_obstacle = false;
    for (std::size_t i = 0; i < unknown_.size(); ++i) {
      if (gap(box.box.lo, box.box.hi, unknown_[i].lo, unknown_[i].hi) > tolerance_) continue;
      on_obstacle = true;
      if (!seen_[i].first_box) seen_[i].first_box = t;
    }
    if (!on_obstacle) phantoms_.insert(box.name);
  }
}

nlohmann::json PerceptionAudit::summary() const
{
  nlohmann::json first_return = nlohmann::json::object(), first_box = nlohmann::json::object(), delay = nlohmann::json::object();
  for (std::size_t i = 0; i < unknown_.size(); ++i) {
    const auto value = [](const std::optional<double> & v) { return v ? nlohmann::json(*v) : nlohmann::json(nullptr); };
    first_return[unknown_[i].name] = value(seen_[i].first_return);
    first_box[unknown_[i].name] = value(seen_[i].first_box);
    delay[unknown_[i].name] = seen_[i].first_return && seen_[i].first_box
                                ? nlohmann::json(*seen_[i].first_box - *seen_[i].first_return) : nlohmann::json(nullptr);
  }
  nlohmann::json names = nlohmann::json::array();
  for (const auto & name : phantoms_) {
    if (names.size() == 16) break;
    names.push_back(name);
  }
  return {{"phantom_boxes", phantoms_.size()}, {"phantom_names", names}, {"first_return_s", first_return},
          {"first_box_s", first_box}, {"detection_delay_s", delay}, {"overreach_max_m", overreach_max_},
          {"excess_m3_max", excess_m3_max_}, {"excess_share_max", excess_share_max_}};
}
}  // namespace mobile_manipulator_campaign
