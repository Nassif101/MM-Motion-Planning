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
  // the review of Tasks 5-6, M1: the subscriptions on the plant's own group and thread, joined in the destructor before
  // any member they touch goes
  group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions options;
  options.callback_group = group_;
  clock_sub_ = node_->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", qos,
    [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        clock_ = seconds(m->clock);
      }
      clock_cv_.notify_all();
    },
    options);
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", qos,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      const auto & p = m->pose.pose;
      const auto & v = m->twist.twist;
      for (double x : {p.position.x, p.position.y, p.orientation.z, p.orientation.w, v.linear.x, v.angular.z})
        if (!std::isfinite(x)) return;  // the whole-branch review, M2: a non-finite state is not taken
      {
        std::lock_guard<std::mutex> lock(mutex_);
        odom_ = *m;
        odom_history_.push_back(*m);
        while (odom_history_.size() > 50) odom_history_.pop_front();
      }
      clock_cv_.notify_all();
    },
    options);
  joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", qos,
    [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      for (double x : m->position)
        if (!std::isfinite(x)) return;
      for (double x : m->velocity)
        if (!std::isfinite(x)) return;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        joints_ = *m;
        joints_history_.push_back(*m);
        while (joints_history_.size() > 50) joints_history_.pop_front();
      }
      clock_cv_.notify_all();
    },
    options);
  lidar_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/livox/lidar", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
      if (!lidar_.load()) return;
      std::lock_guard<std::mutex> lock(mutex_);
      clouds_.push_back(*m);
      while (clouds_.size() > 50) clouds_.pop_front();  // a session that stops reading keeps the latest 5 s
    },
    options);
  movers_sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
    "/scenario/movers", qos,
    [this](geometry_msgs::msg::PoseArray::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (m->poses.size() != mover_names_.size()) {  // the review of Tasks 5-6, M10: another cell's movers
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                             "RosPlant: /scenario/movers has %zu movers, the scenario %zu: ignored", m->poses.size(),
                             mover_names_.size());
        return;
      }
      const double stamp = seconds(m->header.stamp);
      if (stamp < mover_stamp_) return;  // the whole-branch review, I1: an older sample is not taken
      mover_poses_.clear();
      for (const auto & p : m->poses) mover_poses_.emplace_back(p.position.x, p.position.y, p.position.z);
      mover_stamp_ = stamp;
      clock_cv_.notify_all();
    },
    options);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, true);  // its own thread
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_callback_group(group_, node_->get_node_base_interface());
  spin_ = std::make_unique<SpinThread>(executor_);
  // last, so nothing after it can throw and leave it behind: a wait ends on shutdown (the review of Tasks 5-6, M4; the
  // whole-branch review, I2: the flag set under the lock, so the wakeup cannot fall between a check and the sleep)
  shutdown_handle_ = node_->get_node_base_interface()->get_context()->add_on_shutdown_callback([this] {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      shutting_down_ = true;
    }
    clock_cv_.notify_all();
  });
}

bool RosPlant::stopping() const
{
  return shutting_down_ || !node_->get_node_base_interface()->get_context()->is_valid();
}

RosPlant::~RosPlant()
{
  node_->get_node_base_interface()->get_context()->remove_on_shutdown_callback(shutdown_handle_);
  spin_.reset();  // stopped and joined before any member the callbacks touch goes
  // the base stops when commands stop (the plant's watchdog); a last zero command makes it immediate
  if (rclcpp::ok()) cmd_pub_->publish(geometry_msgs::msg::Twist());
}

bool RosPlant::state_reached(double until) const
{
  return odom_ && joints_ && seconds(odom_->header.stamp) >= until - 1e-9 && seconds(joints_->header.stamp) >= until - 1e-9;
}

void RosPlant::configure_arm_path(const mmm::Limits & limits, const mmm::MpcConfig & config,
                                  const std::vector<mobile_manipulator_geometry::Primitive> & primitives)
{
  path_ = std::make_unique<mmc::ArmCommandPath>(limits, config, primitives);
}

void RosPlant::reset(const mmp::ScenarioSetup & scenario, const mmm::State & start, uint64_t)
{
  scenario_ = scenario;
  std::vector<std::string> names;
  for (const auto & m : scenario.movers) names.push_back(m.name);
  std::sort(names.begin(), names.end());
  {
    std::unique_lock<std::mutex> lock(mutex_);
    mover_names_ = names;
    mover_poses_.clear();
    mover_stamp_ = -std::numeric_limits<double>::infinity();
    last_scan_stamp_ = -std::numeric_limits<double>::infinity();
    // the first movers sample too when the scenario has movers (the whole-branch review, I1): the given condition's
    // first cycles plan with them
    const bool ready = clock_cv_.wait_for(lock, std::chrono::duration<double>(wall_timeout_s_), [this] {
      return (clock_ && odom_ && joints_ && (mover_names_.empty() || !mover_poses_.empty())) || stopping();
    });
    if (stopping()) throw std::runtime_error("RosPlant: ROS shut down");
    if (!ready)
      throw std::runtime_error("RosPlant: no /clock, /odom, /joint_states (and /scenario/movers) from the plant bridge");
    t0_ = seconds(odom_->header.stamp);  // the session's time is the state's (the review of Tasks 5-6, I1)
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
  {
    std::lock_guard<std::mutex> lock(mutex_);
    odom = odom_.value_or(nav_msgs::msg::Odometry());
    joints = joints_.value_or(sensor_msgs::msg::JointState());
  }
  mmp::PlantState s;
  s.q = truth_state_.q;  // a joint missing from the message keeps its last value (the whole-branch review, M2)
  s.qd = truth_state_.qd;
  s.t = seconds(odom.header.stamp) - t0_;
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
  s.q_ref = s.q;  // the JTC's own reference is not read over ROS (nothing in the session uses it)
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
    const double entry_lag = std::max(0.0, now - (t0_ + t));  // the session's compute since t, in sim time
    timing_->max_entry_lag_s = std::max(timing_->max_entry_lag_s, entry_lag);
    timing_->sum_entry_lag_s += entry_lag;
    if (now > until) {  // the step's end had passed when it was called: the command applies late
      ++timing_->late_steps;
      timing_->max_late_s = std::max(timing_->max_late_s, now - until);
    }
    // the state at the step's end, not the clock alone: the bridge publishes /clock before that step's state
    const bool reached = clock_cv_.wait_for(lock, std::chrono::duration<double>(wall_timeout_s_),
                                            [&] { return state_reached(until) || stopping(); });
    if (stopping()) throw std::runtime_error("RosPlant: ROS shut down");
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
  // one sample's stamp and positions read together (the whole-branch review, I1), fed at the sample's own time (the
  // review of Tasks 5-6, C1): the world differences the samples for the velocity, and a sample fed again keeps it
  const MoverSample sample = movers_snapshot();
  for (const auto & [name, position] : sample.positions)
    for (const auto & spec : scenario_.movers)
      if (spec.name == name) world.update_mover(name, position, spec.size, sample.stamp - t0_);
}

void RosPlant::set_movers_yield(bool yield)
{
  if (!yield) RCLCPP_WARN(node_->get_logger(), "RosPlant: the bridge's movers yield; --movers-no-yield is not available over ROS");
}

std::optional<mmp::PlantScan> RosPlant::scan()
{
  // the whole-branch review, C2: a scan stamped after the session's time stays queued (the observation pipeline refuses
  // a scan from its future); one before the reset, or not after the last one taken, is dropped
  const double now = t0_ + truth_state_.t + 1e-9;
  while (true) {
    std::optional<sensor_msgs::msg::PointCloud2> cloud;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (clouds_.empty()) return std::nullopt;
      const double stamp = seconds(clouds_.front().header.stamp);
      if (stamp > now) return std::nullopt;
      cloud = std::move(clouds_.front());
      clouds_.pop_front();
      if (stamp < t0_ || stamp <= last_scan_stamp_) continue;
    }
    if (auto s = to_scan(*cloud)) {  // a scan without its sensor pose, or malformed, is skipped
      last_scan_stamp_ = seconds(cloud->header.stamp);
      s->scan = ++scan_seq_;
      return s;
    }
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
    const bool float32 = f.datatype == sensor_msgs::msg::PointField::FLOAT32;
    if (f.name == "x" && float32) off[0] = static_cast<int>(f.offset);
    if (f.name == "y" && float32) off[1] = static_cast<int>(f.offset);
    if (f.name == "z" && float32) off[2] = static_cast<int>(f.offset);
  }
  if (off[0] < 0 || off[1] < 0 || off[2] < 0 || cloud.is_bigendian) return std::nullopt;  // the whole-branch review, C2
  const uint64_t points_total = static_cast<uint64_t>(cloud.width) * cloud.height;
  if (points_total > static_cast<uint64_t>(std::numeric_limits<int>::max())) return std::nullopt;
  // the review of Tasks 5-6, M10: a malformed cloud is skipped, never read out of bounds
  const int need = std::max({off[0], off[1], off[2]}) + static_cast<int>(sizeof(float));
  if (static_cast<int>(cloud.point_step) < need || cloud.data.size() < points_total * cloud.point_step) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "RosPlant: a malformed cloud skipped");
    return std::nullopt;
  }
  // the robot state at the scan's stamp (the review of Tasks 5-6, M3): the latest odometry and joints not after it
  const double stamp = seconds(cloud.header.stamp);
  nav_msgs::msg::Odometry odom;
  sensor_msgs::msg::JointState joints;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (odom_history_.empty() || joints_history_.empty()) return std::nullopt;
    if (stamp < seconds(odom_history_.front().header.stamp) - 0.05) return std::nullopt;  // older than the state kept
    odom = odom_history_.front();
    for (const auto & o : odom_history_)
      if (seconds(o.header.stamp) <= stamp + 1e-9) odom = o;
    joints = joints_history_.front();
    for (const auto & j : joints_history_)
      if (seconds(j.header.stamp) <= stamp + 1e-9) joints = j;
  }
  mmp::PlantScan s;
  const double t = stamp - t0_;
  s.t_start = s.t_end = t;
  s.rays = static_cast<int>(points_total);
  for (int i = 0; i < s.rays; ++i) {
    float p[3];
    for (int k = 0; k < 3; ++k)
      std::memcpy(&p[k], cloud.data.data() + static_cast<std::size_t>(i) * cloud.point_step + off[k], sizeof(float));
    if (p[0] == 0.0F && p[1] == 0.0F && p[2] == 0.0F) continue;  // a ray without a hit (Unity's zeros)
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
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
  b.robot.x = odom.pose.pose.position.x;
  b.robot.y = odom.pose.pose.position.y;
  b.robot.yaw = yaw_of(odom.pose.pose.orientation);
  for (int i = 0; i < 6; ++i) {
    const auto it = std::find(joints.name.begin(), joints.name.end(), profile_.arm_joints[i]);
    const auto k = static_cast<std::size_t>(it - joints.name.begin());
    b.robot.q(i) = it != joints.name.end() && k < joints.position.size() ? joints.position[k] : truth_state_.q(i);
  }
  s.batches.push_back(b);
  return s;
}

RosPlant::MoverSample RosPlant::movers_snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  MoverSample sample;
  sample.stamp = mover_stamp_;
  for (std::size_t i = 0; i < mover_poses_.size() && i < mover_names_.size(); ++i)
    sample.positions.emplace_back(mover_names_[i], mover_poses_[i].head<2>());
  return sample;
}

std::vector<std::pair<std::string, Eigen::Vector2d>> RosPlant::mover_positions() const
{
  return movers_snapshot().positions;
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

std::vector<mmp::MoverClearance> RosPlant::mover_clearances() const
{
  std::vector<mmp::MoverClearance> out;
  for (const auto & m : mover_status()) {
    mmp::MoverClearance c;  // robot_m and panel_m stay +inf: the bridge's truth file has the real ones
    c.name = m.name;
    out.push_back(c);
  }
  return out;
}

std::vector<std::pair<std::string, int>> RosPlant::mover_geoms() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::pair<std::string, int>> out;
  for (const auto & n : mover_names_) out.emplace_back(n, -1);
  return out;
}

void RosPlant::move_body(const std::string &, const Eigen::Vector3d &, double)
{
  throw std::logic_error("move_body: not available over ROS");
}
}  // namespace mobile_manipulator_plant_ros
