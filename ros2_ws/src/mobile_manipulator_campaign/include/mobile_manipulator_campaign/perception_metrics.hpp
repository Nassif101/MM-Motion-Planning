#pragma once
// Perception plan Task 5: the validation side of the perceived condition. It may read what the perception must not:
// the plant's ground truth (where the unknown obstacles really are) and the scans' labels (which geom a return came
// from). It judges the perception's output and feeds nothing back: a perceived box that lies on no unknown obstacle
// is a phantom; an obstacle's detection delay runs from its first lidar return to the first box on it that reached
// the planners.
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include "mobile_manipulator_campaign/observation_adapter.hpp"
#include "mobile_manipulator_perception/types.hpp"

namespace mobile_manipulator_campaign
{
// Something in the plant that the planners were not told about (an obstacle flagged unknown, or a known box the map
// error moved): its true axis-aligned extent and its geom in the plant's model (-1: unknown to the labels).
struct TrueObstacle
{
  std::string name;
  Eigen::Vector3d lo, hi;
  int geom = -1;
};

class PerceptionAudit
{
public:
  // `tolerance_m`: a perceived box within this distance of a true obstacle's extent is that obstacle's (a voxel, the
  // range noise and the margin the layer keeps: 0.15 m).
  explicit PerceptionAudit(std::vector<TrueObstacle> unknown, double tolerance_m = 0.15);
  // A drained scan's labels at its end time: the first return of each unknown obstacle.
  void on_scan(double t_scan_end, const ScanLabels & labels);
  // The boxes the planners have at time t (every cycle, or whenever they change).
  void on_applied(double t, const std::vector<mobile_manipulator_perception::PerceivedBox> & boxes);
  // phantom_boxes: distinct perceived boxes (by name) that lay on no unknown obstacle at some time; phantom_names (at
  // most 16); per unknown obstacle first_return_s, first_box_s and detection_delay_s (null until seen or exported).
  // Task 4-5 review I2, how much more than the obstacles the boxes on them claim: overreach_max_m, the largest
  // distance of a box corner from the nearest unknown obstacle's true extent over the run (a box exact to the voxel
  // reaches a voxel and the noise; a coarsened one far more); excess_m3_max, the largest volume of the applied boxes
  // outside the unknown obstacles grown by the tolerance, at any update; excess_share_max, that volume over the
  // boxes' whole volume at the same update.
  nlohmann::json summary() const;

private:
  struct Seen
  {
    std::optional<double> first_return, first_box;
  };
  std::vector<TrueObstacle> unknown_;
  double tolerance_;
  std::vector<Seen> seen_;
  std::set<std::string> phantoms_;
  double overreach_max_ = 0.0, excess_m3_max_ = 0.0, excess_share_max_ = 0.0;
};
}  // namespace mobile_manipulator_campaign
