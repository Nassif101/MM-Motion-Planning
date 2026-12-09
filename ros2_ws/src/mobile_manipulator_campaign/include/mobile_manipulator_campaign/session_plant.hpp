#pragma once
// Spec 3 Task 5 (design 5.4): the plant a Session runs on. Every call the session makes on its plant goes through this
// interface, so the same session code runs in process on the MuJoCo plant (MujocoPlant, the default) or through ROS on
// the plant bridge (mobile_manipulator_plant_ros::RosPlant). The closed loop's own calls are ClosedLoopPlant's.
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "mobile_manipulator_geometry/robot_model.hpp"
#include "mobile_manipulator_mpc/closed_loop_plant.hpp"
#include "mobile_manipulator_mpc/formulation.hpp"
#include "mobile_manipulator_plant/lidar.hpp"
#include "mobile_manipulator_plant/plant.hpp"
#include "mobile_manipulator_plant/robot_profile.hpp"
#include "mobile_manipulator_plant/types.hpp"

namespace mobile_manipulator_campaign
{
class PerceptionFeed;

class SessionPlant : public mobile_manipulator_mpc::ClosedLoopPlant
{
public:
  // the run's set-up (Session::reset)
  virtual void configure_arm_path(const mobile_manipulator_mpc::Limits & limits, const mobile_manipulator_mpc::MpcConfig & config,
                                  const std::vector<mobile_manipulator_geometry::Primitive> & primitives) = 0;
  virtual void reset(const mobile_manipulator_plant::ScenarioSetup & scenario, const mobile_manipulator_mpc::State & start,
                     uint64_t seed) = 0;
  virtual void set_feed_movers(bool feed) = 0;
  virtual void set_movers_yield(bool yield) = 0;
  virtual void enable_lidar() = 0;
  virtual void set_perception_feed(PerceptionFeed * feed) = 0;

  // the run: the robot's true state and contacts, the scans, the movers, the site
  virtual const mobile_manipulator_plant::PlantState & true_state() const = 0;
  virtual const mobile_manipulator_plant::GroundTruth & truth() const = 0;
  virtual double run_min_self_clearance_m() const = 0;
  virtual long substep_contacts() const = 0;
  virtual std::optional<mobile_manipulator_plant::PlantScan> scan() = 0;
  virtual const mobile_manipulator_plant::RobotProfile & profile() const = 0;
  virtual std::vector<std::pair<std::string, Eigen::Vector2d>> mover_positions() const = 0;
  virtual std::vector<mobile_manipulator_plant::Plant::MoverStatus> mover_status() const = 0;
  // one per mover, in mover_status()'s order (the session indexes them together)
  virtual std::vector<mobile_manipulator_plant::MoverClearance> mover_clearances() const = 0;
  virtual std::vector<std::pair<std::string, int>> mover_geoms() const = 0;
  virtual int scenario_geom(const std::string & box) const = 0;  // a scenario box's geom (a lidar return's label), -1: none
  virtual std::vector<mobile_manipulator_plant::Plant::BodyPose> reserved_positions() const = 0;
  virtual void move_body(const std::string & name, const Eigen::Vector3d & center, double yaw) = 0;
  virtual double last_step_wall_s() const = 0;
  virtual std::string site_checksum() const = 0;
};
}  // namespace mobile_manipulator_campaign
