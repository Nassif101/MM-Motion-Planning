// Spec 3 Task 6: the session's plant through ROS (design 5.4), against fake bridge topics in one process.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <future>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "mobile_manipulator_plant/robot_profile.hpp"
#include "mobile_manipulator_plant_ros/conversions.hpp"
#include "mobile_manipulator_plant_ros/ros_plant.hpp"
#include "mobile_manipulator_plant_ros/spin_thread.hpp"

namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;
namespace mpr = mobile_manipulator_plant_ros;
using namespace std::chrono_literals;

namespace
{
mmp::RobotProfile profile()
{
  const auto share = [](const std::string & p) { return ament_index_cpp::get_package_share_directory(p); };
  return mmp::load_profile(share("mobile_manipulator_plant") + "/robots/mobile_manipulator/profile.yaml", share);
}

template <typename Predicate>
bool eventually(Predicate p, std::chrono::milliseconds limit = 3000ms)
{
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (p()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return p();
}

class RosPlantTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("ros_plant_test_" + std::to_string(++count_));
    clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    joints_ = node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    lidar_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/livox/lidar", 10);
    movers_ = node_->create_publisher<geometry_msgs::msg::PoseArray>("/scenario/movers", 10);
    cmd_ = node_->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(m_);
      last_cmd_ = *m;
    });
  }
  void TearDown() override
  {
    plant_.reset();
    spin_.reset();
  }

  void make_plant(double wall_timeout_s = 3.0)
  {
    plant_ = std::make_unique<mpr::RosPlant>(node_, profile(), wall_timeout_s);
    spin_ = std::make_unique<mpr::SpinThread>(node_);
  }
  void publish_state(double t, double x, double y, double yaw, const mmp::Vec6 & q)
  {
    clock_->publish(mpr::to_clock(t));
    publish_odom_joints(t, x, y, yaw, q);
  }
  void publish_odom_joints(double t, double x, double y, double yaw, const mmp::Vec6 & q)
  {
    mmp::PlantState s;
    s.t = t;
    s.base = {x, y, yaw};
    s.q = q;
    odom_->publish(mpr::to_odometry(s));
    joints_->publish(mpr::to_joint_state(t, {}, {}, q, mmp::Vec6::Zero()));
  }
  // reset on a thread while the bridge's first messages arrive
  void reset_at(double t, double x, double y, double yaw, const mmp::Vec6 & q, mmp::ScenarioSetup setup = {})
  {
    mmm::State start;
    start << x, y, yaw, q;
    auto done = std::async(std::launch::async, [&] { plant_->reset(setup, start, 1); });
    while (done.wait_for(20ms) != std::future_status::ready) publish_state(t, x, y, yaw, q);
    done.get();
  }

  static int count_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<mpr::RosPlant> plant_;
  std::unique_ptr<mpr::SpinThread> spin_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr movers_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  std::mutex m_;
  std::optional<geometry_msgs::msg::Twist> last_cmd_;
};
int RosPlantTest::count_ = 0;
}  // namespace

TEST_F(RosPlantTest, StepPublishesTheCommandAndWaitsForSimTime)
{
  make_plant();
  reset_at(10.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero());  // the session's time starts at the bridge's 10.0
  mmm::Control u = mmm::Control::Zero();
  u(0) = 0.3;
  u(1) = -0.1;
  auto stepped = std::async(std::launch::async, [&] { plant_->step(u, mmm::CycleOutput{}, 1.0, 0.02); });
  clock_->publish(mpr::to_clock(11.0));
  EXPECT_EQ(stepped.wait_for(200ms), std::future_status::timeout);  // session time 1.0: not yet 1.02
  ASSERT_TRUE(eventually([&] {
    std::lock_guard<std::mutex> lock(m_);
    return last_cmd_.has_value();
  }));
  {
    std::lock_guard<std::mutex> lock(m_);
    EXPECT_DOUBLE_EQ(last_cmd_->linear.x, 0.3);
    EXPECT_DOUBLE_EQ(last_cmd_->angular.z, -0.1);
  }
  clock_->publish(mpr::to_clock(11.03));
  publish_odom_joints(11.04, 0.0, 0.0, 0.0, mmp::Vec6::Zero());  // the state at the step's end (20 ms grid)
  EXPECT_EQ(stepped.wait_for(2s), std::future_status::ready);
  stepped.get();
  EXPECT_NEAR(plant_->true_state().t, 1.04, 1e-9);  // the state's own time
}

TEST_F(RosPlantTest, StateFollowsOdomAndJointStates)
{
  make_plant();
  mmp::Vec6 q;
  q << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6;
  reset_at(2.0, 2.0, 3.0, 0.5, q);
  const mmm::State & x = plant_->state();
  EXPECT_DOUBLE_EQ(x(0), 2.0);
  EXPECT_DOUBLE_EQ(x(1), 3.0);
  EXPECT_NEAR(x(2), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(x(3), 0.1);
  EXPECT_DOUBLE_EQ(x(8), 0.6);
  EXPECT_DOUBLE_EQ(plant_->true_state().base.x, 2.0);
  EXPECT_DOUBLE_EQ(plant_->true_state().t, 0.0);
}

TEST_F(RosPlantTest, ScanBecomesOneBatchAtItsStamp)
{
  make_plant();
  tf2_ros::StaticTransformBroadcaster tf(node_);
  geometry_msgs::msg::TransformStamped sensor;
  sensor.header.frame_id = "map";
  sensor.child_frame_id = "livox_frame";
  sensor.transform.translation.x = 1.0;
  sensor.transform.translation.z = 0.4;
  sensor.transform.rotation.w = 1.0;
  tf.sendTransform(sensor);
  reset_at(5.0, 0.76, 0.0, 0.0, mmp::Vec6::Zero());
  plant_->enable_lidar();
  mmp::PlantScan scan;
  scan.t_end = 6.5;
  scan.rays = 10;
  for (int ray : {2, 4, 9}) {
    scan.points.push_back(Eigen::Vector3f(1.0F + ray, 0.5F, 0.1F));
    scan.ray.push_back(ray);
  }
  lidar_->publish(mpr::to_point_cloud(scan));
  std::optional<mmp::PlantScan> got;
  ASSERT_TRUE(eventually([&] { return (got = plant_->scan()).has_value(); }));
  ASSERT_EQ(got->points.size(), 3u);  // the zero slots dropped
  ASSERT_EQ(got->batches.size(), 1u);
  EXPECT_NEAR(got->batches[0].t, 1.5, 1e-9);  // the session's time
  EXPECT_EQ(got->batches[0].points, 3);
  EXPECT_TRUE(got->batches[0].robot.known);
  EXPECT_NEAR(got->batches[0].sensor_position.x(), 1.0, 1e-9);
  EXPECT_NEAR(got->batches[0].sensor_position.z(), 0.4, 1e-9);
  EXPECT_FLOAT_EQ(got->points[2].x(), 10.0F);
  EXPECT_EQ(got->ray[2], 9);
}

TEST_F(RosPlantTest, MoversComeFromScenarioMovers)
{
  make_plant();
  mmp::ScenarioSetup setup;
  setup.movers.resize(2);
  setup.movers[0].name = "w2";
  setup.movers[1].name = "w1";
  reset_at(1.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero(), setup);
  movers_->publish(mpr::to_movers(1.0, {{"w1", 3.0, 4.0, 0.9}, {"w2", -1.0, 2.0, 0.9}}));
  std::vector<std::pair<std::string, Eigen::Vector2d>> m;
  ASSERT_TRUE(eventually([&] { return !(m = plant_->mover_positions()).empty(); }));
  ASSERT_EQ(m.size(), 2u);
  EXPECT_EQ(m[0].first, "w1");
  EXPECT_DOUBLE_EQ(m[0].second.x(), 3.0);
  EXPECT_EQ(m[1].first, "w2");
  EXPECT_DOUBLE_EQ(m[1].second.y(), 2.0);
}

TEST_F(RosPlantTest, StepThrowsWhenTheClockStops)
{
  make_plant(0.3);
  reset_at(1.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero());
  EXPECT_THROW(plant_->step(mmm::Control::Zero(), mmm::CycleOutput{}, 5.0, 0.02), std::runtime_error);
}

TEST_F(RosPlantTest, MoveBodyIsRefused)
{
  make_plant();
  EXPECT_THROW(plant_->move_body("reserved/0", Eigen::Vector3d::Zero(), 0.0), std::logic_error);
}

// The review of Tasks 5-6, I1: a step ends with the state at its end, not with the clock alone (the bridge publishes
// /clock before /odom and /joint_states of the same step).
TEST_F(RosPlantTest, StepEndsWithTheStateAtItsEndNotTheClockAlone)
{
  make_plant();
  reset_at(10.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero());
  auto stepped = std::async(std::launch::async, [&] { plant_->step(mmm::Control::Zero(), mmm::CycleOutput{}, 0.0, 0.02); });
  clock_->publish(mpr::to_clock(10.03));
  EXPECT_EQ(stepped.wait_for(300ms), std::future_status::timeout);  // the clock is there, the state at 10.02 is not
  mmp::Vec6 q = mmp::Vec6::Constant(0.2);
  publish_odom_joints(10.02, 1.5, 0.0, 0.0, q);
  ASSERT_EQ(stepped.wait_for(2s), std::future_status::ready);
  stepped.get();
  EXPECT_DOUBLE_EQ(plant_->state()(0), 1.5);
  EXPECT_DOUBLE_EQ(plant_->state()(3), 0.2);
  EXPECT_NEAR(plant_->true_state().t, 0.02, 1e-9);
}

// The review of Tasks 5-6, C1: the movers' velocity comes from their samples' own stamps, not from the session's cycles
// (/scenario/movers at 20 Hz, update_world at 50 Hz).
TEST_F(RosPlantTest, MoverVelocityFollowsTheSamplesStamps)
{
  make_plant();
  mmp::ScenarioSetup setup;
  setup.movers.resize(1);
  setup.movers[0].name = "w1";
  setup.movers[0].size = {0.5, 0.5, 1.8};
  reset_at(10.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero(), setup);
  mmm::World world;
  movers_->publish(mpr::to_movers(10.0, {{"w1", 2.0, 0.0, 0.9}}));
  ASSERT_TRUE(eventually([&] { return !plant_->mover_positions().empty(); }));
  plant_->update_world(world, 0.0);
  movers_->publish(mpr::to_movers(10.05, {{"w1", 2.04, 0.0, 0.9}}));  // 0.8 m/s
  ASSERT_TRUE(eventually([&] { return std::abs(plant_->mover_positions().at(0).second.x() - 2.04) < 1e-9; }));
  for (double t : {0.06, 0.08, 0.10}) {  // session cycles after the sample, none bringing a new one
    plant_->update_world(world, t);
    const auto states = world.mover_states(t);
    ASSERT_EQ(states.size(), 1u);
    EXPECT_NEAR(states[0].velocity.x(), 0.8, 1e-6) << "at " << t;
  }
}

// The cross-check (v2_worker_crossing_nav): the session reads mover_clearances()[i] for each mover_status() entry
// near the robot, so the ROS plant gives one entry per mover in that order (no ground truth: infinite distances).
TEST_F(RosPlantTest, MoverClearancesHaveOneEntryPerMover)
{
  make_plant();
  mmp::ScenarioSetup setup;
  setup.movers.resize(2);
  setup.movers[0].name = "w2";
  setup.movers[1].name = "w1";
  reset_at(1.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero(), setup);
  movers_->publish(mpr::to_movers(1.0, {{"w1", 3.0, 4.0, 0.9}, {"w2", -1.0, 2.0, 0.9}}));
  ASSERT_TRUE(eventually([&] { return !plant_->mover_positions().empty(); }));
  const auto status = plant_->mover_status();
  const auto clearances = plant_->mover_clearances();
  ASSERT_EQ(clearances.size(), status.size());
  for (std::size_t i = 0; i < status.size(); ++i) {
    EXPECT_EQ(clearances[i].name, status[i].name);
    EXPECT_TRUE(std::isinf(clearances[i].robot_m));
    EXPECT_TRUE(std::isinf(clearances[i].panel_m));
  }
}

// The review of Tasks 5-6, M3: a scan's robot state (the self-filter's) is the one at its stamp.
TEST_F(RosPlantTest, ScanTakesTheRobotStateAtItsStamp)
{
  make_plant();
  tf2_ros::StaticTransformBroadcaster tf(node_);
  geometry_msgs::msg::TransformStamped sensor;
  sensor.header.frame_id = "map";
  sensor.child_frame_id = "livox_frame";
  sensor.transform.rotation.w = 1.0;
  tf.sendTransform(sensor);
  reset_at(5.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero());
  plant_->enable_lidar();
  publish_odom_joints(5.10, 1.0, 0.0, 0.0, mmp::Vec6::Zero());
  publish_odom_joints(5.12, 2.0, 0.0, 0.0, mmp::Vec6::Zero());
  std::this_thread::sleep_for(200ms);
  mmp::PlantScan scan;
  scan.t_end = 5.10;
  scan.rays = 2;
  scan.points.push_back(Eigen::Vector3f(1.0F, 0.0F, 0.0F));
  scan.ray.push_back(0);
  lidar_->publish(mpr::to_point_cloud(scan));
  std::optional<mmp::PlantScan> got;
  ASSERT_TRUE(eventually([&] { return (got = plant_->scan()).has_value(); }));
  EXPECT_DOUBLE_EQ(got->batches.at(0).robot.x, 1.0);  // not the latest (2.0)
}

// The review of Tasks 5-6, M10: malformed input is skipped, not read out of bounds or half-applied.
TEST_F(RosPlantTest, MalformedInputIsSkipped)
{
  make_plant();
  tf2_ros::StaticTransformBroadcaster tf(node_);
  geometry_msgs::msg::TransformStamped sensor;
  sensor.header.frame_id = "map";
  sensor.child_frame_id = "livox_frame";
  sensor.transform.rotation.w = 1.0;
  tf.sendTransform(sensor);
  mmp::ScenarioSetup setup;
  setup.movers.resize(2);
  setup.movers[0].name = "w1";
  setup.movers[1].name = "w2";
  reset_at(5.0, 0.0, 0.0, 0.0, mmp::Vec6::Zero(), setup);
  plant_->enable_lidar();
  mmp::PlantScan scan;
  scan.t_end = 5.0;
  scan.rays = 100;
  auto cloud = mpr::to_point_cloud(scan);
  cloud.data.resize(16 * 10);  // shorter than width x point_step
  lidar_->publish(cloud);
  movers_->publish(mpr::to_movers(5.0, {{"w1", 1.0, 1.0, 0.9}}));  // one mover where the scenario has two
  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(plant_->scan().has_value());
  EXPECT_TRUE(plant_->mover_positions().empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
