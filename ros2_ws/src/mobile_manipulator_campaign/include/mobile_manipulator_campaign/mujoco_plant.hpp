#pragma once
// The MuJoCo plant behind the closed loop's plant interface (MuJoCo plant plan Tasks 4 and 6). Ideal mode: B5's command
// as joint velocities, B5 sees the plant's state. Realistic mode (after configure_arm_path): the node's arm command path
// (ArmCommandPath: B5 sees the arm reference, the arm gets streams and holds, the JTC starting each on receipt, after the
// plant's command delay); B5 sees the plant's state after its state delay.
#include <limits>
#include <memory>
#include <string>

#include "mobile_manipulator_campaign/arm_command_path.hpp"
#include "mobile_manipulator_campaign/perception_feed.hpp"
#include "mobile_manipulator_campaign/session_plant.hpp"
#include "mobile_manipulator_mpc/closed_loop_plant.hpp"
#include "mobile_manipulator_plant/plant.hpp"

namespace mobile_manipulator_campaign
{
class MujocoPlant : public SessionPlant
{
public:
  MujocoPlant(mobile_manipulator_plant::RobotProfile profile, std::string site_mjcf, mobile_manipulator_plant::PlantMode mode);
  // A new run: the scenario's boxes and movers, the base and arm at `start` (B5's state layout).
  void reset(const mobile_manipulator_plant::ScenarioSetup & scenario, const mobile_manipulator_mpc::State & start,
             uint64_t seed) override;
  // The realistic mode's arm command path from B5's limits, configuration and collision primitives (run_case does it).
  void configure_arm_path(const mobile_manipulator_mpc::Limits & limits, const mobile_manipulator_mpc::MpcConfig & config,
                          const std::vector<mobile_manipulator_geometry::Primitive> & primitives) override;
  bool realistic() const { return path_ != nullptr; }
  const mobile_manipulator_mpc::State & measured() const { return measured_; }
  int reanchors() const { return reanchors_; }

  const mobile_manipulator_mpc::State & state() const override { return x_; }
  const mobile_manipulator_mpc::Control & executed() const override { return executed_; }
  bool at_rest() const override { return plant_.base_at_rest(); }
  void step(const mobile_manipulator_mpc::Control & command, const mobile_manipulator_mpc::CycleOutput & cycle, double t,
            double dt) override;
  void update_world(mobile_manipulator_mpc::World & world, double t) override;
  // Perception plan Task 1: false withholds the movers' ground truth from the planners' world (the perceived
  // condition: they arrive as tracks from the lidar); true, the default: update_world feeds them as before.
  void set_feed_movers(bool feed) override { feed_movers_ = feed; }
  // Perception plan Task 4: with a feed, update_world writes what the perception has given the planners (its boxes,
  // its tracks) and nothing else. The feed outlives the plant's use of it (the session owns both).
  void set_perception_feed(PerceptionFeed * feed) override { perception_feed_ = feed; }
  std::optional<double> true_min_clearance() const override { return truth_.min_clearance_m; }
  std::optional<Eigen::Matrix<double, 6, 1>> previous_arm_velocity() const override
  {
    if (!path_) return std::nullopt;
    return path_->reference_v();
  }
  int contacts() const override { return static_cast<int>(truth_.contacts.size()); }

  mobile_manipulator_plant::Plant & plant() { return plant_; }
  const mobile_manipulator_plant::GroundTruth & truth() const override { return truth_; }
  // Perception plan Task 6b: the smallest distance between the robot's own collision pairs (the panel against B5's
  // self links, the distal arm against the base) over the run's samples since reset; +inf beyond the plant's reach.
  double run_min_self_clearance_m() const override { return run_min_self_clearance_m_; }

  // Spec 3 Task 5: the rest of the session's calls, forwarded to the MuJoCo plant
  void set_movers_yield(bool yield) override { plant_.set_movers_yield(yield); }
  void enable_lidar() override { plant_.enable_lidar(); }
  const mobile_manipulator_plant::PlantState & true_state() const override { return plant_.true_state(); }
  long substep_contacts() const override { return plant_.substep_contacts(); }
  std::optional<mobile_manipulator_plant::PlantScan> scan() override { return plant_.scan(); }
  const mobile_manipulator_plant::RobotProfile & profile() const override { return plant_.profile(); }
  std::vector<std::pair<std::string, Eigen::Vector2d>> mover_positions() const override { return plant_.mover_positions(); }
  std::vector<mobile_manipulator_plant::Plant::MoverStatus> mover_status() const override { return plant_.mover_status(); }
  std::vector<mobile_manipulator_plant::MoverClearance> mover_clearances() const override { return plant_.mover_clearances(); }
  std::vector<std::pair<std::string, int>> mover_geoms() const override { return plant_.mover_geoms(); }
  int scenario_geom(const std::string & box) const override;
  std::vector<mobile_manipulator_plant::Plant::BodyPose> reserved_positions() const override { return plant_.reserved_positions(); }
  void move_body(const std::string & name, const Eigen::Vector3d & center, double yaw) override
  {
    plant_.move_body(name, center, yaw);
  }
  double last_step_wall_s() const override { return plant_.last_step_wall_s(); }
  std::string site_checksum() const override;

private:
  void refresh();

  mobile_manipulator_plant::Plant plant_;
  mobile_manipulator_plant::PlantMode mode_;
  mobile_manipulator_plant::ScenarioSetup scenario_;
  std::unique_ptr<ArmCommandPath> path_;
  mobile_manipulator_plant::ArmReference last_arm_;
  const mobile_manipulator_mpc::World * world_ = nullptr;
  int reanchors_ = 0;
  bool feed_movers_ = true;
  PerceptionFeed * perception_feed_ = nullptr;
  mobile_manipulator_mpc::State measured_ = mobile_manipulator_mpc::State::Zero();
  mobile_manipulator_mpc::State x_ = mobile_manipulator_mpc::State::Zero();
  mobile_manipulator_mpc::Control executed_ = mobile_manipulator_mpc::Control::Zero();
  mobile_manipulator_plant::GroundTruth truth_;
  double run_min_self_clearance_m_ = std::numeric_limits<double>::infinity();
};
}  // namespace mobile_manipulator_campaign
