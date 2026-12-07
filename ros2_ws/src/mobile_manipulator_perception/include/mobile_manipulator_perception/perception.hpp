#pragma once
// The perception pipeline per lidar observation (design "Pipeline, per drained scan"): map-frame points, the
// self-filter, map subtraction, the tracker (plan Task 8: worker tracks; their returns and the candidates' stay out of
// the layer), the persistent voxel layer and its exports. Deterministic: its outputs depend only on
// the observations given (compute_s aside).
#include <memory>

#include "mobile_manipulator_perception/box_export.hpp"
#include "mobile_manipulator_perception/map_subtraction.hpp"
#include "mobile_manipulator_perception/route_layer.hpp"
#include "mobile_manipulator_perception/self_filter.hpp"
#include "mobile_manipulator_perception/tracker.hpp"
#include "mobile_manipulator_perception/voxel_layer.hpp"

namespace mobile_manipulator_perception
{
class Perception
{
public:
  // `route_grid`: the route planner's grid for the route layer; null: no route layer (runs without generated routes).
  Perception(PerceptionConfig config, SelfFilter self, MapSubtraction known,
             std::shared_ptr<const mobile_manipulator_routing::GridSnapshot> route_grid);
  // std::invalid_argument for an observation that does not end after the previous one.
  PerceptionUpdate update(const mobile_manipulator_routing::LidarObservation & observation);
  const VoxelLayer & layer() const { return layer_; }
  const PerceptionConfig & config() const { return config_; }
  void reset();

private:
  PerceptionConfig config_;
  SelfFilter self_;
  MapSubtraction known_;
  std::shared_ptr<const mobile_manipulator_routing::GridSnapshot> route_grid_;
  Tracker tracker_;
  VoxelLayer layer_;
  BoxExport export_;
  std::vector<PerceivedBox> boxes_;
  std::uint64_t boxes_revision_ = 0, route_revision_ = 0;
  double last_route_t_ = 0.0, last_t_ = 0.0;
  bool any_ = false, any_route_ = false;
};
}  // namespace mobile_manipulator_perception
