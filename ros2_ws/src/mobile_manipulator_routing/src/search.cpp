#include "mobile_manipulator_routing/search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mobile_manipulator_routing
{
using Outcome = smac::SmacPlannerLattice::Outcome;

const char * to_string(SearchStatus status)
{
  switch (status) {
    case SearchStatus::Pending: return "pending";
    case SearchStatus::Found: return "found";
    case SearchStatus::InvalidStart: return "invalid_start";
    case SearchStatus::InvalidGoal: return "invalid_goal";
    case SearchStatus::NoPath: return "no_path";
    case SearchStatus::BudgetExhausted: return "budget_exhausted";
    case SearchStatus::Canceled: return "canceled";
    case SearchStatus::Stale: return "stale";
    case SearchStatus::Rejected: return "rejected";
  }
  return "unknown";
}

namespace
{
std::shared_ptr<const GridSnapshot> unknown_as_free(const GridSnapshot & grid)
{
  auto known = grid.known();
  auto observed = grid.observed();
  for (auto & c : known) if (c == Cell::Unknown) c = Cell::Free;
  for (auto & c : observed) if (c == Cell::Unknown) c = Cell::Free;
  return std::make_shared<const GridSnapshot>(grid.width(), grid.height(), grid.resolution(), grid.origin(),
                                              std::move(known), std::move(observed), InflationParameters{},
                                              grid.revision());
}

void validate(const SearchConfiguration & c)
{
  if (c.lattice.lattice_filepath.empty()) throw std::invalid_argument("the route planner needs a lattice file");
  if (c.lattice.max_iterations <= 0 || !std::isfinite(c.lattice.tolerance) || c.lattice.tolerance < 0.0f ||
      !std::isfinite(c.max_point_step_m) || c.max_point_step_m <= 0.0 || c.max_path_poses == 0 ||
      c.max_path_poses > 100000 || c.connector_radius_cells < 0 || c.refusal_retries < 0)
    throw std::invalid_argument("invalid route planner limits");
}
}  // namespace

RoutePlanner::RoutePlanner(std::shared_ptr<const GridSnapshot> grid_in, const smac::Footprint & smac_footprint,
                           Polygon validation_footprint_in, SearchConfiguration configuration_in)
: grid(std::move(grid_in)), validation_footprint(std::move(validation_footprint_in)),
  configuration(std::move(configuration_in))
{
  if (!grid) throw std::invalid_argument("the route planner needs a grid");
  validate(configuration);
  costmap = std::make_shared<const smac::LayeredCostmap>(smac::build_costmap(*grid, smac_footprint,
                                                                             configuration.costmap));
  validation_grid = unknown_as_free(*grid);
  FootprintChecker check(validation_grid, validation_footprint);  // validates the polygon
  (void)check;
  smac = std::make_shared<smac::SmacPlannerLattice>(configuration.lattice, costmap->costmap.getResolution());
}

namespace
{
// One Smac search from a start to a goal with its swept validation and its re-plans around refused segments: the whole
// of a search without an approach, and each part of a route planned through poses. The planner's one Smac port serves
// a leg from its first advance to its end.
class Leg
{
public:
  Leg(std::shared_ptr<RoutePlanner> planner, const Pose2 & start, const Pose2 & goal)
  : planner_(std::move(planner)), start_(start), goal_(goal) {}

  SearchStatus status() const { return status_; }
  const std::string & reason() const { return reason_; }
  const std::vector<Pose2> & poses() const { return poses_; }  // the last plan checked; the route once Found
  bool smoothed() const { return smoothed_; }
  const SearchStatistics & statistics() const { return statistics_; }

  // Smac iterations, then validation cell tests, up to `budget`, which is reduced by the work done.
  void advance(WorkBudget & budget, const std::function<bool()> & canceled)
  {
    if (status_ != SearchStatus::Pending || budget.expansions == 0 || budget.cell_tests == 0) return;
    if (!check_ && !search(budget)) return;

    const auto before = budget.cell_tests;
    const auto status = check_->advance(budget.cell_tests, canceled);
    statistics_.cell_tests += before - budget.cell_tests;
    if (status == CheckStatus::Pending) return;
    if (status == CheckStatus::Canceled) { finish(SearchStatus::Canceled, "search canceled"); return; }
    if (status == CheckStatus::Clear) { accept(); return; }
    note_blocking();
    if (checking_smoothed_) { start_check(false); return; }
    refuse(planner_->smac->smoothed() ?
           "the smoothed and the raw plan failed the swept validation" : "the plan failed the swept validation");
  }

private:
  void finish(SearchStatus status, std::string reason)
  {
    status_ = status;
    reason_ = std::move(reason);
    check_.reset();
  }

  // Smac's part: true when its plan is ready for the validation.
  bool search(WorkBudget & budget)
  {
    Outcome outcome;
    if (!started_) {
      started_ = true;
      if (!costmap_) costmap_ = planner_->costmap;
      outcome = planner_->smac->begin(costmap_, start_.x, start_.y, start_.yaw, goal_.x, goal_.y, goal_.yaw);
    } else {
      outcome = planner_->smac->outcome();
    }
    if (outcome == Outcome::Pending) {
      const auto iterations = static_cast<int>(std::min<std::size_t>(budget.expansions,
                                                                     std::numeric_limits<int>::max()));
      const int before = planner_->smac->iterations();
      outcome = planner_->smac->advance(iterations);
      const auto used = static_cast<std::size_t>(std::max(planner_->smac->iterations() - before, 0));
      budget.expansions -= std::min(used, budget.expansions);
      update_statistics();
      if (outcome == Outcome::Pending) return false;
    }
    update_statistics();
    if (outcome != Outcome::Found && outcome != Outcome::Pending && statistics_.refusal_retries > 0) {
      refuse(std::string("the re-plan ended: ") + smac::to_string(outcome));  // keeps the first refusal's reason
      return false;
    }
    switch (outcome) {
      case Outcome::Found: found(); break;
      case Outcome::StartOutsideMapBounds:
      case Outcome::StartOccupied: finish(SearchStatus::InvalidStart, smac::to_string(outcome)); return false;
      case Outcome::GoalOutsideMapBounds: finish(SearchStatus::InvalidGoal, smac::to_string(outcome)); return false;
      case Outcome::NoValidPathCouldBeFound: finish(SearchStatus::NoPath, smac::to_string(outcome)); return false;
      case Outcome::PlannerTimedOut: finish(SearchStatus::BudgetExhausted, smac::to_string(outcome)); return false;
      case Outcome::Pending: return false;
    }
    return check_.has_value();
  }

  static std::vector<Pose2> poses_of(const smac::Plan & plan)
  {
    std::vector<Pose2> out;
    out.reserve(plan.size());
    for (const auto & p : plan) out.push_back({p.x, p.y, smac::getYaw(p.orientation)});
    return out;
  }

  void note_blocking()
  {
    if (check_ && check_->blocking_cell()) blocking_.push_back(*check_->blocking_cell());
  }

  // After a refusal: true when a re-plan starts (on the next advance), false when the refusal stands
  bool retry()
  {
    if (blocking_.empty() ||
        static_cast<int>(statistics_.refusal_retries) >= planner_->configuration.refusal_retries)
      return false;
    auto marked = std::make_shared<smac::LayeredCostmap>(*costmap_);
    auto & cm = marked->costmap;
    const auto & grid = *planner_->grid;
    std::size_t changed = 0;
    // the blocking cell and its 8-neighbours, each below lethal raised to lethal (occupied and no-information cells
    // are left as they are); Smac's obstacle heuristic stays the unmarked costmap's (cached, as upstream)
    for (const auto & cell : blocking_)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          if (!grid.contains(cell.x + dx, cell.y + dy)) continue;
          const auto centre = grid.cell_center(cell.x + dx, cell.y + dy);
          unsigned int mx = 0, my = 0;
          if (!cm.worldToMap(centre.x, centre.y, mx, my)) continue;
          if (cm.getCost(mx, my) < smac::kLethalObstacle) {
            cm.setCost(mx, my, smac::kLethalObstacle);
            ++changed;
          }
        }
    if (changed == 0) return false;  // review M2: nothing new to avoid, so a re-plan would repeat the last attempt
    if (!first_end_ && !poses_.empty()) first_end_ = poses_.back();
    costmap_ = std::move(marked);
    blocking_.clear();
    ++statistics_.refusal_retries;
    started_ = false;
    check_.reset();
    poses_.clear();
    smoothed_ = false;
    return true;
  }

  void refuse(std::string reason)
  {
    const bool first = refusal_.empty();
    if (first) refusal_ = reason;
    if (retry()) return;
    const auto n = statistics_.refusal_retries;
    // review M1: the re-plans and how the last one ended
    finish(SearchStatus::Rejected, n == 0 ? refusal_ : refusal_ + "; re-planned " + std::to_string(n) +
           (n == 1 ? " time" : " times") + " around the refused segments without a validated route (the last: " +
           (first ? refusal_ : reason) + ")");
  }

  void start_check(bool smoothed)
  {
    checking_smoothed_ = smoothed;
    const auto & plan = smoothed ? planner_->smac->plan() : planner_->smac->raw_plan();
    poses_ = poses_of(plan);
    smoothed_ = smoothed;
    if (!checker_) checker_.emplace(planner_->validation_grid, planner_->validation_footprint);
    check_.emplace(checker_->motion(poses_, planner_->configuration.max_point_step_m));
  }

  void found()
  {
    const auto & smac = *planner_->smac;
    const bool replan = statistics_.refusal_retries > 0;  // a re-plan's failure keeps the refusal
    if (smac.plan().empty()) {
      if (replan) refuse("the re-plan returned an empty plan");
      else finish(SearchStatus::NoPath, "the planner returned an empty plan");
      return;
    }
    if (smac.plan().size() > planner_->configuration.max_path_poses) {
      if (replan) refuse("the re-plan exceeds the pose limit");
      else finish(SearchStatus::BudgetExhausted, "the plan exceeds the pose limit");
      return;
    }
    start_check(smac.smoothed());
  }

  void accept()
  {
    if (first_end_ && (std::hypot(poses_.back().x - first_end_->x, poses_.back().y - first_end_->y) > 1e-9 ||
                       std::abs(std::remainder(poses_.back().yaw - first_end_->yaw, 2.0 * M_PI)) > 1e-9)) {
      // review I1: the marks made the goal pose invalid for Smac, which returned another node within its tolerance
      refuse("the re-planned route ends elsewhere than the first attempt's");
      return;
    }
    status_ = SearchStatus::Found;
    reason_ = smoothed_ ? "smoothed plan validated" :
      (planner_->smac->smoothed() ? "smoothed plan failed validation; raw plan validated" : "raw plan validated");
    if (statistics_.refusal_retries > 0)
      reason_ += " after " + std::to_string(statistics_.refusal_retries) + " re-plans around refused segments";
    check_.reset();
  }

  void update_statistics()
  {
    statistics_.expansions = static_cast<std::size_t>(std::max(planner_->smac->iterations(), 0));
    statistics_.generated = planner_->smac->graph_size();
    statistics_.peak_queue = std::max(statistics_.peak_queue, planner_->smac->queue_size());
  }

  std::shared_ptr<RoutePlanner> planner_;
  Pose2 start_, goal_;
  SearchStatus status_ = SearchStatus::Pending;
  std::string reason_;
  std::vector<Pose2> poses_;
  bool smoothed_ = false;
  SearchStatistics statistics_;
  bool started_ = false;
  std::optional<FootprintChecker> checker_;
  std::optional<MotionCheck> check_;
  bool checking_smoothed_ = false;
  // Route refusal retry: the costmap Smac searches (the planner's, or a copy marked around refusing cells), the cells
  // that blocked this attempt's checks, the first refusal's reason
  std::shared_ptr<const smac::LayeredCostmap> costmap_;
  std::vector<CellIndex> blocking_;
  std::string refusal_;
  std::optional<Pose2> first_end_;  // where the first attempt's route ended: a re-plan must end there too (review I1)
};
}  // namespace

struct Search::Impl
{
  std::shared_ptr<RoutePlanner> planner;
  SearchRequest request;
  SearchResult output;
  std::optional<Leg> leg;

  void finish(SearchStatus status, std::string reason)
  {
    output.status = status;
    output.reason = std::move(reason);
    leg.reset();
  }

  void accept()
  {
    const auto & poses = output.poses;
    output.resolved_goal = poses.back();
    output.length_m = 0.0;
    bool translating = false;
    for (std::size_t i = 1; i < poses.size(); ++i) {
      const double d = std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      output.length_m += d;
      translating = translating || d > 1e-12;
    }
    output.kind = translating ? PathKind::Translating : PathKind::Stationary;
  }

  const SearchResult & advance(WorkBudget budget, const std::function<bool()> & canceled,
                              std::optional<Revisions> current)
  {
    if (output.status != SearchStatus::Pending) return output;
    if (current) {
      if (current->map == 0) current->map = planner->grid->revision();
      if (*current != request.revisions) { finish(SearchStatus::Stale, "input revisions changed"); return output; }
    }
    if (canceled && canceled()) { finish(SearchStatus::Canceled, "search canceled"); return output; }
    if (budget.expansions == 0 || budget.cell_tests == 0) return output;

    if (!leg) leg.emplace(planner, request.start, request.goal);
    leg->advance(budget, canceled);
    output.statistics = leg->statistics();
    if (leg->status() == SearchStatus::Pending) return output;
    if (leg->status() != SearchStatus::Canceled) {
      output.poses = leg->poses();
      output.smoothed = leg->smoothed();
    }
    if (leg->status() == SearchStatus::Found) accept();
    finish(leg->status(), leg->reason());
    return output;
  }
};

Search::Search(std::shared_ptr<RoutePlanner> planner, SearchRequest request)
: impl_(std::make_unique<Impl>())
{
  if (!planner) throw std::invalid_argument("a search needs a route planner");
  impl_->planner = std::move(planner);
  impl_->request = request;
  auto & output = impl_->output;
  output.requested_goal = request.goal;
  output.resolved_goal = request.goal;
  if (request.revisions.map && request.revisions.map != impl_->planner->grid->revision()) {
    impl_->request.revisions = request.revisions;
    output.revisions = request.revisions;
    impl_->finish(SearchStatus::Stale, "request map revision does not match its snapshot");
    return;
  }
  impl_->request.revisions.map = impl_->planner->grid->revision();
  output.revisions = impl_->request.revisions;
  if (!finite(request.start)) { impl_->finish(SearchStatus::InvalidStart, "nonfinite start pose"); return; }
  if (!finite(request.goal)) { impl_->finish(SearchStatus::InvalidGoal, "nonfinite goal pose"); return; }
}

Search::~Search() = default;
Search::Search(Search &&) noexcept = default;
Search & Search::operator=(Search &&) noexcept = default;

const SearchResult & Search::advance(WorkBudget budget, const std::function<bool()> & canceled,
                                     const std::optional<Revisions> & current_revisions)
{
  return impl_->advance(budget, canceled, current_revisions);
}

const SearchResult & Search::result() const { return impl_->output; }

void Search::cancel()
{
  if (impl_->output.status == SearchStatus::Pending) impl_->finish(SearchStatus::Canceled, "search canceled");
}
}  // namespace mobile_manipulator_routing
