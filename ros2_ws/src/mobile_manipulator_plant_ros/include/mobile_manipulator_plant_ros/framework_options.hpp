#pragma once
// Spec 3 Task 6 (the review of Tasks 5-6, M5-M7): what framework_node does around run_campaign. It refuses
// plant_campaign's options that have no effect over ROS, marks the summary's ground-truth keys as not measured here (the
// bridge's plant_truth.json has them), and records its timing.
#include <nlohmann/json.hpp>

#include "mobile_manipulator_campaign/campaign_args.hpp"
#include "mobile_manipulator_plant_ros/ros_plant.hpp"

namespace mobile_manipulator_plant_ros
{
// std::invalid_argument for --mode other than realistic, --map-error, --profile, --start-nudge, --movers-no-yield
// (the bridge builds the plant: its profile, its boxes, its start, its movers).
void refuse_options_without_effect(const mobile_manipulator_campaign::CampaignArgs & args);
// The summary with plant_contacts, plant_substep_contacts, plant_min_clearance_m, plant_min_self_clearance_m and
// site_checksum null (also in each goal), the movers' walked_m, blocked_s, triggered and finished null, the worker
// statistics' contact, near-stop and distance figures null, the perception audit's occlusion, first-return and
// detection-delay figures null, and "ground_truth": "plant_truth.json (the plant bridge)".
nlohmann::json without_ground_truth(nlohmann::json summary);
// steps, late_steps, max_late_s, max_entry_lag_s, mean_entry_lag_s.
nlohmann::json timing_record(const RosPlant::Timing & timing);
}  // namespace mobile_manipulator_plant_ros
