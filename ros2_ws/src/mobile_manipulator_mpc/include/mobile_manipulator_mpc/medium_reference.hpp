#pragma once
// B5's references in reference_source: medium (Phase 5A spec Section 2, plan Task 10): the medium layer's plan as the
// route B5 tracks (its samples, then the Nav2 route's remainder from the splice) and, by arc length on that route, the
// heading, speed and posture the plan asks for; and the per-cycle rule that falls back to the frozen B5.
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_mpc/formulation.hpp"
#include "mobile_manipulator_mpc/route.hpp"

namespace mobile_manipulator_mpc
{
// One sample of a medium plan (mobile_manipulator_interfaces/MediumPlanSample without ROS).
struct MediumSample
{
  double s, x, y, yaw, speed;
  Eigen::Matrix<double, 6, 1> q;
  double t = 0.0;  // phase 5B: the sample's plan time (s from the plan's stamp); 0 from a publisher without times
};

class MediumReference
{
public:
  // The route: the samples' positions, then (when splice_s is before its end) the Nav2 route from splice_s on, joined
  // at its point there. Arc length on it is the samples' own distance along their positions (consecutive samples at
  // one position, a turn on the spot, share it). `comfort`: the posture beyond the samples. Throws
  // std::invalid_argument for fewer than two samples, a non-finite sample or samples that do not span a route.
  // An explicitly stationary nav2_route also accepts an in-place plan: zero arc length, final sample yaw/posture,
  // and zero translational speed. This preserves heading-only planning without a fabricated XY segment.
  // With MediumSpeedIndex::Time the sample times must not decrease and must rise over a moving plan
  // (std::invalid_argument otherwise); Arc ignores them.
  MediumReference(std::vector<MediumSample> samples, const Route & nav2_route, double splice_s,
                  const Eigen::Matrix<double, 6, 1> & comfort, MediumSpeedIndex index = MediumSpeedIndex::Arc);

  const Route & route() const { return route_; }
  double goal_s() const { return route_.length(); }  // the Nav2 goal is the route's end
  double samples_length() const { return s_.back(); }  // where the samples end on the route
  // Whether arc length s lies on the Nav2 remainder after the samples (the one check the arc lookups and B5's
  // trajectory reading share; Task 2a review M3).
  bool beyond_samples(double s) const;

  // At arc length s on route(): between samples linear in s (yaw by its shortest turn), at a run of samples at one s
  // the last of them; beyond the samples with a Nav2 remainder the route's tangent, infinity (B5's own progress speed)
  // and the comfort pose, without one the last sample's values.
  double yaw_at(double s) const;
  double speed_at(double s) const;
  // Phase 5B: the plan's speed at plan time tau, linear between samples; before the first and after the last sample
  // that sample's speed (never extrapolated); 0 for an in-place plan.
  double speed_at_time(double tau) const;
  // Task 1 review I1: where the plan is at plan time tau, the samples' arc linear in t (clamped to the end samples);
  // 0 for an in-place plan.
  double arc_at_time(double tau) const;
  // Task 2a (trajectory): the heading (shortest turn) and the posture at plan time tau, linear between samples in t,
  // the end samples' beyond them; for an in-place plan as well (its samples carry the turn's times).
  double yaw_at_time(double tau) const;
  Eigen::Matrix<double, 6, 1> posture_at_time(double tau) const;
  Eigen::Matrix<double, 6, 1> posture_at(double s) const;
  // The arc length of the sample nearest `base` among those within the first metre (the first cycle's progress hint).
  double start_hint(const Eigen::Vector2d & base) const;

private:
  // The index of the last sample at or before s (the run's last at equal s), and whether s lies beyond the samples.
  size_t index_at(double s) const;

  std::vector<MediumSample> samples_;
  std::vector<double> s_;  // each sample's arc length on route_
  Route route_;
  bool remainder_;
  Eigen::Matrix<double, 6, 1> comfort_;
};

// Phase 5B slice 1: the speed B5's progress reference takes from the plan at arc length s and plan time tau. Arc:
// speed_at(s). Time: max(speed_at(s), breakaway_mps) while s < arc_at_time(tau + 0.5), else speed_at(s): a fresh plan
// from rest (its arc speed the measured ~0) is lifted to the breakaway while the plan is ahead of the robot then or
// within 0.5 s (Task 1 review I1; Task 2's floor, the user's option 1): at least the breakaway there, which can be above
// the plan's own speed from rest; otherwise the plan's arc speed. (speed_at_time is no longer used by it; tests only.)
double medium_progress_speed(const MediumReference & medium, double s, double tau, MediumSpeedIndex index,
                             double breakaway_mps);

enum class MediumFallback { None, NoPlan, Stale, RouteId, Offset, Infeasible };
// Why a cycle in reference_source: medium falls back to the frozen B5 (None: it follows the plan): no plan (age NaN),
// a plan for another route than the active one, a plan older than medium_stale_s, or the measured base farther than
// medium_max_offset_m from the plan's route. (Infeasible, E1: a run of infeasible plans followed longer than
// medium_max_infeasible_s; MediumSwitch decides it.)
MediumFallback medium_fallback(double plan_age_s, uint64_t plan_route, uint64_t active_route, double offset_m,
                               const MpcConfig & config);
const char * to_string(MediumFallback reason);
}  // namespace mobile_manipulator_mpc
