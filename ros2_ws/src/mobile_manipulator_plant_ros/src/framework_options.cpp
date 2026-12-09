// Spec 3 Task 6 (the review of Tasks 5-6, M5-M7): what framework_node does around run_campaign.
#include "mobile_manipulator_plant_ros/framework_options.hpp"

#include <stdexcept>

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;

namespace mobile_manipulator_plant_ros
{
void refuse_options_without_effect(const mmc::CampaignArgs & args)
{
  const mmc::SessionConfig & c = args.config;
  if (c.mode != mmp::PlantMode::Realistic) throw std::invalid_argument("framework_node: --mode realistic (the plant bridge's)");
  if (!c.map_error.empty()) throw std::invalid_argument("framework_node: --map-error has no effect over ROS (the bridge builds the boxes)");
  if (!c.profile.empty()) throw std::invalid_argument("framework_node: --profile has no effect over ROS (the bridge loads its own)");
  if (c.start_nudge_rad != 0.0) throw std::invalid_argument("framework_node: --start-nudge has no effect over ROS (the bridge places the robot)");
  if (!c.movers_yield) throw std::invalid_argument("framework_node: --movers-no-yield has no effect over ROS (the bridge's movers yield)");
}

nlohmann::json without_ground_truth(nlohmann::json summary)
{
  for (const char * key : {"plant_contacts", "plant_substep_contacts", "plant_min_clearance_m", "plant_min_self_clearance_m",
                           "site_checksum"})
    if (summary.contains(key)) summary[key] = nullptr;
  if (summary.contains("goals") && summary["goals"].is_array())
    for (auto & goal : summary["goals"])
      for (const char * key : {"plant_contacts", "plant_min_clearance_m"})
        if (goal.contains(key)) goal[key] = nullptr;
  if (summary.contains("mover_status") && summary["mover_status"].is_array())
    for (auto & mover : summary["mover_status"])
      for (const char * key : {"walked_m", "blocked_s", "triggered", "finished"})
        if (mover.contains(key)) mover[key] = nullptr;
  // the whole-branch review, I4: the worker statistics from contacts and clearances, the audit's figures from the
  // panel's pose, the labels and the movers' status
  if (summary.contains("worker_stats") && summary["worker_stats"].is_array())
    for (auto & worker : summary["worker_stats"])
      for (const char * key : {"contact_ticks_moving", "contact_ticks_stopped", "stopped_near_s", "min_robot_m",
                               "min_panel_m", "median_robot_m"})
        if (worker.contains(key)) worker[key] = nullptr;
  if (summary.contains("perception_audit") && summary["perception_audit"].is_object())
    for (const char * key : {"occlusion", "occluded_scans_any", "occluded_scans_all", "first_return_s", "detection_delay_s"})
      if (summary["perception_audit"].contains(key)) summary["perception_audit"][key] = nullptr;
  summary["ground_truth"] = "plant_truth.json (the plant bridge)";
  return summary;
}

nlohmann::json timing_record(const RosPlant::Timing & t)
{
  return {{"steps", t.steps}, {"late_steps", t.late_steps}, {"max_late_s", t.max_late_s},
          {"max_entry_lag_s", t.max_entry_lag_s},
          {"mean_entry_lag_s", t.steps > 0 ? t.sum_entry_lag_s / static_cast<double>(t.steps) : 0.0}};
}
}  // namespace mobile_manipulator_plant_ros
