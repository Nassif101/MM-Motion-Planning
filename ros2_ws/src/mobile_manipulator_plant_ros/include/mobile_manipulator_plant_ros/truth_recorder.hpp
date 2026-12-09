#pragma once
// Spec 3 Task 2: the run's ground truth from the plant, written to plant_truth.json in the run directory with the
// keys the in-process summaries use: plant_contacts (50 Hz ticks with at least one robot contact),
// plant_substep_contacts, plant_min_clearance_m, plant_min_self_clearance_m (null when infinite), and the bridge's
// timing. The file is written on finish, or, unfinished ("finished": false), when the recorder is destroyed first.

#include <limits>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "mobile_manipulator_plant/types.hpp"

namespace mobile_manipulator_plant_ros
{
class TruthRecorder
{
public:
  TruthRecorder(std::string path, nlohmann::json header);
  ~TruthRecorder();
  TruthRecorder(const TruthRecorder &) = delete;
  TruthRecorder & operator=(const TruthRecorder &) = delete;
  void tick(const mobile_manipulator_plant::GroundTruth & g);
  void finish(long substep_contacts, nlohmann::json timing);
  // The record as it would be written now.
  nlohmann::json record() const;

private:
  void write() const;
  std::string path_;
  nlohmann::json header_, timing_ = nlohmann::json::object();
  long contact_ticks_ = 0;
  std::optional<long> substep_contacts_;
  double min_clearance_ = std::numeric_limits<double>::infinity();
  double min_self_clearance_ = std::numeric_limits<double>::infinity();
  bool finished_ = false;
};
}  // namespace mobile_manipulator_plant_ros
