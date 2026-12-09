// Spec 3 Task 2: the plant bridge (design 5.1).
#include "mobile_manipulator_plant_ros/bridge.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>
#include <thread>

#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <controller_manager/controller_manager.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "mobile_manipulator_campaign/closed_loop_case.hpp"
#include "mobile_manipulator_campaign/scenario_setup.hpp"
#include "mobile_manipulator_plant/plant.hpp"
#include "mobile_manipulator_plant/robot_profile.hpp"
#include "mobile_manipulator_plant_ros/arm_link.hpp"
#include "mobile_manipulator_plant_ros/base_command_latch.hpp"
#include "mobile_manipulator_plant_ros/conversions.hpp"
#include "mobile_manipulator_plant_ros/pacer.hpp"
#include "mobile_manipulator_plant_ros/spin_thread.hpp"
#include "mobile_manipulator_plant_ros/truth_recorder.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmp = mobile_manipulator_plant;

namespace mobile_manipulator_plant_ros
{
namespace
{
constexpr double kStepS = 0.002;   // the plant's physics step
constexpr long kStateEvery = 10;   // 50 Hz: /odom, the transform, /joint_states, the ground truth
constexpr long kMoversEvery = 25;  // 20 Hz: /scenario/movers

std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }

std::string text_of(const mjModel * m, const char * name)
{
  const int id = mj_name2id(m, mjOBJ_TEXT, name);
  return id < 0 ? "" : std::string(m->text_data + m->text_adr[id]);
}

std::string hostname()  // the machine the plant runs on, as the in-process session records it
{
  char name[256] = "";
  return gethostname(name, sizeof(name)) == 0 ? std::string(name) : std::string();
}

double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void sleep_until_seconds(double t)
{
  std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(t))));
}
}  // namespace

struct PlantBridge::Impl
{
  rclcpp::Node::SharedPtr node;
  BridgeConfig config;
  std::unique_ptr<mmp::Plant> plant;
  mmp::ScenarioSetup setup;
  mmp::JointTarget arm_target;  // the start joints until the controller manager writes (Task 4)
  std::unique_ptr<TruthRecorder> truth;
  std::unique_ptr<WheelOdometer> wheels;
  std::mutex command_mutex;  // the /cmd_vel callback, the arm link (the controller manager's threads) and the loop
  BaseCommandLatch latch;
  double sim_t = 0.0;
  ArmLinkState arm_measured;  // the plant's measured arm after the last step, for the hardware plugin
  std::array<std::string, 6> arm_joints;  // the profile's, in the plant's order

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr movers_pub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;

  // Task 4 (design 5.2): the arm's controller manager in this process, stepped by the loop on sim time; declared last
  // so it goes before the plant
  std::shared_ptr<rclcpp::Executor> cm_executor;
  std::shared_ptr<controller_manager::ControllerManager> cm;
  std::unique_ptr<SpinThread> cm_spin;
  bool arm_linked = false;  // arm_link() holds this bridge's callbacks
  void start_controller_manager();
  void stop_controller_manager();
  // the whole-branch review, I8: the controller manager stopped and the link cleared however the bridge goes, also
  // when the controller manager failed to start after the link was set
  ~Impl()
  {
    stop_controller_manager();
    if (arm_linked) arm_link() = {};
  }
};

void PlantBridge::Impl::start_controller_manager()
{
  // the link first: the controller manager loads MujocoArmSystem when the robot description arrives
  arm_linked = true;
  arm_link().joint_names = arm_joints;
  arm_link().read = [this] {
    std::lock_guard<std::mutex> lock(command_mutex);
    return arm_measured;
  };
  arm_link().write = [this](const ArmLinkTarget & t) {
    std::lock_guard<std::mutex> lock(command_mutex);
    for (int i = 0; i < 6; ++i) {
      arm_target.q(i) = t.q[i];
      arm_target.v(i) = t.v[i];
      arm_target.a(i) = t.a[i];
    }
  };
  // as arm_control.launch.py starts ros2_control_node: controllers.yaml, sim time, the arm's description topic; not
  // the bridge's own arguments (its node name, its parameters)
  rclcpp::NodeOptions options = controller_manager::get_cm_node_options();
  options.use_global_arguments(false);
  options.arguments({"--ros-args", "--params-file", share("mobile_manipulator_control") + "/config/controllers.yaml",
                     "-p", "use_sim_time:=true", "-r", "robot_description:=/arm/robot_description"});
  cm_executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  cm = std::make_shared<controller_manager::ControllerManager>(cm_executor, "controller_manager", "", options);
  cm_executor->add_node(cm);
  cm_spin = std::make_unique<SpinThread>(cm_executor);
}

void PlantBridge::Impl::stop_controller_manager()
{
  if (!cm) return;
  cm_spin.reset();  // stopped and joined, even if it had not started spinning yet
  cm_executor->remove_node(cm);
  cm.reset();
  arm_link() = {};
  arm_linked = false;
}

PlantBridge::PlantBridge(rclcpp::Node::SharedPtr node, BridgeConfig config) : impl_(std::make_unique<Impl>())
{
  Impl & s = *impl_;
  s.node = node;
  s.config = config;
  // the whole-branch review, M6: what it cannot run with, before it loads anything
  if (config.cell.empty()) throw std::invalid_argument("plant_bridge: no cell");
  if (config.run_dir.empty()) throw std::invalid_argument("plant_bridge: no run_dir");
  if (!(config.real_time_factor > 0.0) || !std::isfinite(config.real_time_factor))
    throw std::invalid_argument("plant_bridge: real_time_factor must be finite and > 0");
  if (!(config.clock_hz > 0.0) || !std::isfinite(config.clock_hz))
    throw std::invalid_argument("plant_bridge: clock_hz must be finite and > 0");

  // the cell as the in-process session builds it: the scenario's boxes and movers, its start pose and arm pose, the
  // seed's start perturbation
  const mmc::ClosedLoopCase c = mmc::make_case(config.cell, "");
  s.setup = mmc::scenario_setup(c.bench->scene(), config.cell);
  const mmc::StartPerturbation start = mmc::perturbed_start(c.start, config.seed, true, 0.0);
  const std::string profile_path = share("mobile_manipulator_plant") + "/robots/mobile_manipulator/profile.yaml";
  auto profile = mmp::load_profile(profile_path, share);
  profile.lidar.scan_mode = "instant";  // the user's ruling (design 5.1): each scan cast at once, as Unity's sensor
  s.plant = std::make_unique<mmp::Plant>(profile, share("mobile_manipulator_plant") + "/models/site_v2.xml",
                                         mmp::PlantMode::Realistic);
  const mmp::Vec6 q0 = start.start.segment<6>(3);
  s.plant->reset(s.setup, {start.start(0), start.start(1), start.start(2)}, q0, config.seed);
  s.plant->enable_lidar();
  s.arm_target = {s.plant->state().q, mmp::Vec6::Zero(), mmp::Vec6::Zero()};
  for (int i = 0; i < 6; ++i) {
    s.arm_measured.q[i] = s.plant->state().q(i);
    s.arm_measured.qd[i] = s.plant->state().qd(i);
  }
  s.wheels = std::make_unique<WheelOdometer>(profile.effective_track_m, profile.wheel_radius_m);
  s.arm_joints = profile.arm_joints;

  std::filesystem::create_directories(config.run_dir);
  s.truth = std::make_unique<TruthRecorder>(
    config.run_dir + "/plant_truth.json",
    nlohmann::json{{"cell", config.cell}, {"seed", config.seed}, {"profile", profile_path},
                   {"plant_profile", "mujoco-realistic"}, {"scan_mode", "instant"},
                   {"site_checksum", text_of(s.plant->model(), "site_checksum")},
                   {"start", {start.start(0), start.start(1), start.start(2)}},
                   {"real_time_factor_set", config.real_time_factor}, {"host", hostname()}});

  const rclcpp::QoS qos(10);  // reliable, as the C++ ROS-TCP endpoint published Unity's topics
  s.clock_pub = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", qos);
  s.odom_pub = node->create_publisher<nav_msgs::msg::Odometry>("/odom", qos);
  s.joints_pub = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", qos);
  s.lidar_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", qos);
  s.movers_pub = node->create_publisher<geometry_msgs::msg::PoseArray>("/scenario/movers", qos);
  s.tf = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
  s.cmd_sub = node->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", qos, [&s](geometry_msgs::msg::Twist::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      s.latch.receive(m->linear.x, m->angular.z, s.sim_t);
    });
  if (config.arm_control) s.start_controller_manager();
}

PlantBridge::~PlantBridge() = default;

void PlantBridge::run(const std::atomic<bool> * also_stop)
{
  Impl & s = *impl_;
  Pacer pacer(s.config.real_time_factor, steady_seconds, sleep_until_seconds);
  const long clock_every = std::max(1L, std::lround(1.0 / (s.config.clock_hz * kStepS)));
  s.clock_pub->publish(to_clock(0.0));
  for (long k = 0; !stop_ && !(also_stop && also_stop->load()) && rclcpp::ok(); ++k) {
    mmp::PlantCommand command;
    {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      command = s.latch.command();
      command.arm.target = s.arm_target;
    }
    const mmp::PlantState & state = s.plant->step(command, kStepS);
    {
      std::lock_guard<std::mutex> lock(s.command_mutex);
      s.sim_t = state.t;
      for (int i = 0; i < 6; ++i) {
        s.arm_measured.q[i] = state.q(i);
        s.arm_measured.qd[i] = state.qd(i);
      }
    }
    s.wheels->advance(state.v, state.omega, kStepS);
    const long n = k + 1;
    if (n % clock_every == 0) s.clock_pub->publish(to_clock(state.t));
    if (n % kStateEvery == 0) {
      // the JTC at its 50 Hz on sim time, in this loop (the arm loop stays in step with physics at any factor)
      if (s.cm && s.cm->is_resource_manager_initialized()) {
        const rclcpp::Time now(static_cast<int64_t>(std::llround(state.t * 1e9)), RCL_ROS_TIME);
        const auto period = rclcpp::Duration::from_seconds(kStateEvery * kStepS);
        s.cm->read(now, period);
        s.cm->update(now, period);
        s.cm->write(now, period);
      }
      s.odom_pub->publish(to_odometry(state));
      s.tf->sendTransform(to_base_transform(state));
      s.joints_pub->publish(to_joint_state(state.t, s.wheels->angles(), s.wheels->speeds(), state.q, state.qd));
      s.truth->tick(s.plant->ground_truth(), state.t);
    }
    if (n % kMoversEvery == 0) {  // an empty array on cells without movers, as Unity published
      std::vector<MoverPose> movers;
      for (const auto & [name, p] : s.plant->mover_positions()) {
        double height = 0.0;
        for (const auto & spec : s.setup.movers)
          if (name == spec.name) height = spec.size.z();
        movers.push_back({name, p.x(), p.y(), height / 2.0});
      }
      s.movers_pub->publish(to_movers(state.t, movers));
    }
    while (auto scan = s.plant->scan()) s.lidar_pub->publish(to_point_cloud(*scan));
    pacer.wait_for(state.t);
  }
  nlohmann::json movers = nlohmann::json::array();
  for (const auto & m : s.plant->mover_status())
    movers.push_back({{"name", m.name}, {"x", m.position.x()}, {"y", m.position.y()}, {"walked_m", m.walked},
                      {"blocked_s", m.blocked_s}, {"triggered", m.triggered}, {"finished", m.finished}});
  s.truth->finish(s.plant->substep_contacts(), {{"movers", movers},
                                                {"real_time_factor", pacer.achieved_factor(s.sim_t)},
                                                {"max_lag_s", pacer.max_lag_s()},
                                                {"steps", pacer.steps()},
                                                {"late_steps", pacer.late_steps()},
                                                {"stalls", pacer.stalls()},
                                                {"sim_time_s", s.sim_t}});
}
}  // namespace mobile_manipulator_plant_ros
