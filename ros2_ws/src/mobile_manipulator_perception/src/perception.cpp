#include "mobile_manipulator_perception/perception.hpp"

#include <chrono>
#include <stdexcept>

namespace mobile_manipulator_perception
{
Perception::Perception(PerceptionConfig config, SelfFilter self, MapSubtraction known,
                       std::shared_ptr<const mobile_manipulator_routing::GridSnapshot> route_grid)
: config_(config), self_(std::move(self)), known_(std::move(known)), route_grid_(std::move(route_grid)), layer_(config),
  export_(config)
{
}

void Perception::reset()
{
  layer_.clear();
  export_.reset();
  boxes_.clear();
  boxes_revision_ = route_revision_ = layer_.revision();
  last_route_t_ = last_t_ = 0.0;
  any_ = any_route_ = false;
}

PerceptionUpdate Perception::update(const mobile_manipulator_routing::LidarObservation & observation)
{
  const auto start = std::chrono::steady_clock::now();
  if (any_ && !(observation.t_end > last_t_))
    throw std::invalid_argument("Perception: an observation that does not end after the previous one");
  any_ = true;
  last_t_ = observation.t_end;
  PerceptionUpdate update;
  update.t_scan_end = observation.t_end;

  ScanPoints points = to_map_points(observation);
  update.self_removed = self_.apply(observation, points);
  const ScanPoints clearing = points;  // every return that is not the robot's own crossed free space up to its end
  update.known_removed = known_.apply(points);
  update.unexplained = points.size();
  layer_.integrate(clearing, points, observation.t_end);

  if (layer_.revision() != boxes_revision_) {
    boxes_ = export_.update(layer_);
    boxes_revision_ = layer_.revision();
  }
  update.boxes = boxes_;
  if (route_grid_ && layer_.revision() != route_revision_ &&
      (!any_route_ || observation.t_end - last_route_t_ >= config_.route_period_s - 1e-9)) {
    update.route = route_cells(layer_, *route_grid_);
    route_revision_ = layer_.revision();
    last_route_t_ = observation.t_end;
    any_route_ = true;
  }
  update.compute_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  return update;
}
}  // namespace mobile_manipulator_perception
