// Spec 3 Task 6: the session's plant through ROS, on the plant bridge (design 5.4).
#include "mobile_manipulator_plant_ros/ros_plant.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "mobile_manipulator_campaign/perception_feed.hpp"
#include "mobile_manipulator_plant_ros/conversions.hpp"

namespace mmc = mobile_manipulator_campaign;
namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;

namespace mobile_manipulator_plant_ros
{
namespace
{
double seconds(const builtin_interfaces::msg::Time & t) { return t.sec + 1e-9 * t.nanosec; }

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

RosPlant::RosPlant(rclcpp::Node::SharedPtr node, mmp::RobotProfile profile, double wall_timeout_s, std::shared_ptr<Timing> timing)
: node_(std::move(node)), profile_(std::move(profile)), wall_timeout_s_(wall_timeout_s),
  timing_(timing ? std::move(timing) : std::make_shared<Timing>())
{
  const rclcpp::QoS qos(10);
  cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", qos);
  arm_pub_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", qos);
  clock_sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>("/clock", qos, [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      clock_ = seconds(m->clock);
    }
    clock_cv_.notify_all();
  });
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("/odom", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = *m;
  });
  joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", qos, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      joints_ = *m;
    });
  jtc_sub_ = node_->create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
    "/arm_controller/controller_state", qos, [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr m) {
      if (m->reference.positions.size() != 6) return;
      Eigen::Matrix<double, 6, 1> q;
      for (int i = 0; i < 6; ++i) q(i) = m->reference.positions[i];
      std::lock_guard<std::mutex> lock(mutex_);
      q_ref_ = q;
    });
  lidar_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/livox/lidar", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!lidar_) return;
      clouds_.push_back(*m);
      while (clouds_.size() > 50) clouds_.pop_front();  // a session that stops reading keeps the latest 5 s
    });
  movers_sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
    "/scenario/movers", qos, [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      mover_poses_.clear();
      for (const auto & p : m->poses) mover_poses_.emplace_back(p.position.x, p.position.y, p.position.z);
    });
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
}

RosPlant::~RosPlant()
{
  // the base stops when commands stop (the plant's watchdog); a last zero command makes it immediate
  if (rclcpp::ok()) cmd_pub_->publish(geometry_msgs::msg::Twist());
}

double RosPlant::clock_now() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return clock_.value_or(0.0);
}

void RosPlant::configure_arm_path(const mmm::Limits & limits, const mmm::MpcConfig & config,
                                  const std::vector<mobile_manipulator_geometry::Primitive> & primitives)
{
  path_ = std::make_unique<mmc::ArmCommandPath>(limits, config, primitives);
}

void RosPlant::reset(const mmp::ScenarioSetup & scenario, const mmm::State & start, uint64_t)
{
  scenario_ = scenario;
  mover_names_.clear();
  for (const auto & m : scenario.movers) mover_names_.push_back(m.name);
  std::sort(mover_names_.begin(), mover_names_.end());
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const bool ready = clock_cv_.wait_for(lock, std::chrono::duration<double>(wall_timeout_s_),
                                          [this] { return clock_ && odom_ && joints_; });
    if (!ready) throw std::runtime_error("RosPlant: no /clock, /odom and /joint_states from the plant bridge");
    t0_ = *clock_;
    clouds_.clear();
  }
  if (path_) path_->reset();
  last_arm_ = mmp::ArmReference{};
  world_ = nullptr;
  refresh();
  const double off = std::hypot(measured_(0) - start(0), measured_(1) - start(1));
  if (off > 0.01)
    RCLCPP_WARN(node_->get_logger(), "RosPlant: the robot stands %.3f m from the session's start (another cell or seed?)", off);
}

void RosPlant::refresh()
{
  nav_msgs::msg::Odometry odom;
  sensor_msgs::msg::JointState joints;
  std::optional<Eigen::Matrix<double, 6, 1>> q_ref;
  double clock = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    odom = odom_.value_or(nav_msgs::msg::Odometry());
    joints = joints_.value_or(sensor_msgs::msg::JointState());
    q_ref = q_ref_;
    clock = clock_.value_or(0.0);
  }
  mmp::PlantState s;
  s.t = clock - t0_;
  s.base = {odom.pose.pose.position.x, odom.pose.pose.position.y, yaw_of(odom.pose.pose.orientation)};
  s.v = odom.twist.twist.linear.x;
  s.omega = odom.twist.twist.angular.z;
  for (int i = 0; i < 6; ++i) {  // the arm joints by name, in the profile's order
    const auto it = std::find(joints.name.begin(), joints.name.end(), profile_.arm_joints[i]);
    if (it == joints.name.end()) continue;
    const auto k = static_cast<std::size_t>(it - joints.name.begin());
    if (k < joints.position.size()) s.q(i) = joints.position[k];
    if (k < joints.velocity.size()) s.qd(i) = joints.velocity[k];
  }
  s.q_ref = q_ref.value_or(s.q);
  truth_state_ = s;  // the profile has no state delays: what the bridge reports is the plant's state
  measured_ << s.base.x, s.base.y, s.base.yaw, s.q;
  executed_ << s.v, s.omega, s.qd;
  if (path_) {  // as MujocoPlant: B5 sees the arm reference, the arm's executed velocity is the reference's
    x_ = path_->b5_state(measured_, s.t);
    executed_.tail<6>() = path_->reference_v();
  } else {
    x_ = measured_;
  }
}

bool RosPlant::at_rest() const
{
  return std::abs(truth_state_.v) < profile_.rest_linear_mps && std::abs(truth_state_.omega) < profile_.rest_yaw_radps;
}

std::optional<Eigen::Matrix<double, 6, 1>> RosPlant::previous_arm_velocity() const
{
  if (!path_) return std::nullopt;
  return path_->reference_v();
}

void RosPlant::step(const mmm::Control & command, const mmm::CycleOutput & cycle, double t, double dt)
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = command(0);
  twist.angular.z = command(1);
  cmd_pub_->publish(twist);
  if (path_) {  // the stream wholebody_mpc_node would send, to the real JTC
    if (auto sent = path_->command(cycle, measured_, t, world_, command.head<2>())) {
      last_arm_ = *sent;
      arm_pub_->publish(to_joint_trajectory(last_arm_, profile_.arm_joints));
    }
  }
  const double until = t0_ + t + dt;
  ++timing_->steps;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    const double now = clock_.value_or(0.0);
    if (now > until) {  // the step's end had passed when it was called: the command applies late
      ++timing_->late_steps;
      timing_->max_late_s = std::max(timing_->max_late_s, now - until);
    }
    const bool reached = clock_cv_.wait_for(lock, std::chrono::duration<double>(wall_timeout_s_),
                                            [&] { return clock_ && *clock_ >= until - 1e-9; });
    if (!reached)
      throw std::runtime_error("RosPlant: sim time did not reach " + std::to_string(t + dt) + " s within " +
                               std::to_string(wall_timeout_s_) + " s of wall time (is the plant bridge running?)");
  }
  refresh();
}

void RosPlant::update_world(mmm::World & world, double t)
{
  world_ = &world;
  if (perception_feed_) {
    perception_feed_->apply(world, t);
    return;
  }
  if (!feed_movers_) return;
  for (const auto & [name, position] : mover_positions())
    for (const auto & spec : scenario_.movers)
      if (spec.name == name) world.update_mover(name, position, spec.size, t);
}

void RosPlant::set_movers_yield(bool yield)
{
  if (!yield) RCLCPP_WARN(node_->get_logger(), "RosPlant: the bridge's movers yield; --movers-no-yield is not available over ROS");
}

std::optional<mmp::PlantScan> RosPlant::scan()
{
  while (true) {
    std::optional<sensor_msgs::msg::PointCloud2> cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (clouds_.empty()) return std::nullopt;
      cloud = std::move(clouds_.front());
      clouds_.pop_front();
    }
    if (auto s = to_scan(*cloud)) return s;  // a scan without its sensor pose is skipped
  }
}

std::optional<mmp::PlantScan> RosPlant::to_scan(const sensor_msgs::msg::PointCloud2 & cloud)
{
  // the sensor's pose at the scan's stamp, without waiting (a wait runs on sim time: at a low real-time factor it would
  // hold the session's cycle); else the latest, at most one 20 ms transform period older
  geometry_msgs::msg::TransformStamped sensor;
  try {
    sensor = tf_buffer_->lookupTransform("map", cloud.header.frame_id, tf2_ros::fromMsg(cloud.header.stamp));
  } catch (const tf2::TransformException &) {
    try {
      sensor = tf_buffer_->lookupTransform("map", cloud.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "RosPlant: scan without its sensor pose: %s", e.what());
      return std::nullopt;
    }
  }
  int off[3] = {-1, -1, -1};
  for (const auto & f : cloud.fields) {
    if (f.name == "x") off[0] = static_cast<int>(f.offset);
    if (f.name == "y") off[1] = static_cast<int>(f.offset);
    if (f.name == "z") off[2] = static_cast<int>(f.offset);
  }
  if (off[0] < 0 || off[1] < 0 || off[2] < 0) return std::nullopt;
  mmp::PlantScan s;
  const double t = seconds(cloud.header.stamp) - t0_;
  s.t_start = s.t_end = t;
  s.rays = static_cast<int>(cloud.width * cloud.height);
  for (int i = 0; i < s.rays; ++i) {
    float p[3];
    for (int k = 0; k < 3; ++k)
      std::memcpy(&p[k], cloud.data.data() + static_cast<std::size_t>(i) * cloud.point_step + off[k], sizeof(float));
    if (p[0] == 0.0F && p[1] == 0.0F && p[2] == 0.0F) continue;  // a ray without a hit (Unity's zeros)
    s.points.emplace_back(p[0], p[1], p[2]);
    s.dt.push_back(0.0F);
    s.ray.push_back(i);
    s.geom.push_back(-1);  // no ground-truth labels over ROS
    s.cls.push_back(mmp::HitClass::Other);
  }
  mmp::CastBatch b;  // an instant scan: one batch at its stamp
  b.t = t;
  b.first_point = 0;
  b.points = static_cast<int>(s.points.size());
  b.first_ray = 0;
  b.rays = s.rays;
  b.sensor_position = {sensor.transform.translation.x, sensor.transform.translation.y, sensor.transform.translation.z};
  b.sensor_rotation = Eigen::Quaterniond(sensor.transform.rotation.w, sensor.transform.rotation.x, sensor.transform.rotation.y,
                                         sensor.transform.rotation.z);
  b.robot.known = true;
  b.robot.x = truth_state_.base.x;
  b.robot.y = truth_state_.base.y;
  b.robot.yaw = truth_state_.base.yaw;
  b.robot.q = truth_state_.q;
  s.batches.push_back(b);
  return s;
}

std::vector<std::pair<std::string, Eigen::Vector2d>> RosPlant::mover_positions() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::pair<std::string, Eigen::Vector2d>> out;
  for (std::size_t i = 0; i < mover_poses_.size() && i < mover_names_.size(); ++i)
    out.emplace_back(mover_names_[i], mover_poses_[i].head<2>());
  return out;
}

std::vector<mmp::Plant::MoverStatus> RosPlant::mover_status() const
{
  std::vector<mmp::Plant::MoverStatus> out;
  for (const auto & [name, p] : mover_positions()) {
    mmp::Plant::MoverStatus m;
    m.name = name;
    m.position = p;
    out.push_back(m);
  }
  return out;
}

std::vector<std::pair<std::string, int>> RosPlant::mover_geoms() const
{
  std::vector<std::pair<std::string, int>> out;
  for (const auto & n : mover_names_) out.emplace_back(n, -1);
  return out;
}

void RosPlant::move_body(const std::string &, const Eigen::Vector3d &, double)
{
  throw std::logic_error("move_body: not available over ROS");
}
}  // namespace mobile_manipulator_plant_ros
