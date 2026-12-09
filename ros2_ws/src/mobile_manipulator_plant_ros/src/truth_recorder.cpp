// Spec 3 Task 2: the run's ground truth from the plant, in the in-process summaries' keys.
#include "mobile_manipulator_plant_ros/truth_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <utility>

namespace mobile_manipulator_plant_ros
{
namespace
{
nlohmann::json finite_or_null(double v) { return std::isfinite(v) ? nlohmann::json(v) : nlohmann::json(nullptr); }
}  // namespace

TruthRecorder::TruthRecorder(std::string path, nlohmann::json header) : path_(std::move(path)), header_(std::move(header)) {}

TruthRecorder::~TruthRecorder()
{
  if (finished_) return;
  try {
    write();
  } catch (...) {  // a destructor must not throw; the file is then missing, which the runner reports
  }
}

void TruthRecorder::tick(const mobile_manipulator_plant::GroundTruth & g)
{
  if (!g.contacts.empty()) ++contact_ticks_;
  min_clearance_ = std::min(min_clearance_, g.min_clearance_m);
  min_self_clearance_ = std::min(min_self_clearance_, g.min_self_clearance_m);
}

void TruthRecorder::finish(long substep_contacts, nlohmann::json timing)
{
  substep_contacts_ = substep_contacts;
  timing_ = std::move(timing);
  finished_ = true;
  write();
}

nlohmann::json TruthRecorder::record() const
{
  nlohmann::json r = header_;
  r["plant_contacts"] = contact_ticks_;
  r["plant_substep_contacts"] = substep_contacts_ ? nlohmann::json(*substep_contacts_) : nlohmann::json(nullptr);
  r["plant_min_clearance_m"] = finite_or_null(min_clearance_);
  r["plant_min_self_clearance_m"] = finite_or_null(min_self_clearance_);
  for (const auto & [key, value] : timing_.items()) r[key] = value;
  r["finished"] = finished_;
  return r;
}

void TruthRecorder::write() const
{
  std::ofstream out(path_);
  out << record().dump(2) << "\n";
}
}  // namespace mobile_manipulator_plant_ros
