// Perception plan Task 6b (the plant review's Critical): the plant sees the robot touching itself. Robot geoms collide
// only through explicit pairs (contype 6 / conaffinity 1); until Task 6b the only pairs were the panel against the
// base, so the panel folded into the upper arm, or a wrist link driven into the chassis, passed through and counted
// as no contact. The pairs now follow B5's self rows (the panel against B5's self links) and the arm links that can
// swing down against the base. Every qualified pose stays contact-free, so no run changes.
#include <gtest/gtest.h>

#include <fstream>
#include <random>
#include <sstream>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "mobile_manipulator_geometry/footprint_projection.hpp"
#include "mobile_manipulator_mpc/collision.hpp"
#include "mobile_manipulator_mpc/model.hpp"
#include "mobile_manipulator_plant/plant.hpp"
#include "mobile_manipulator_plant/robot_profile.hpp"

namespace mmm = mobile_manipulator_mpc;
namespace mmp = mobile_manipulator_plant;
namespace mg = mobile_manipulator_geometry;

namespace
{
std::string share(const std::string & package) { return ament_index_cpp::get_package_share_directory(package); }
std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}
const mmp::RobotProfile & profile()
{
  static const mmp::RobotProfile instance = mmp::load_profile(share("mobile_manipulator_plant") + "/robots/mobile_manipulator/profile.yaml", share);
  return instance;
}
// B5's collision model with its self links (wholebody_mpc.yaml collision.self_links)
mmm::CollisionModel b5_model()
{
  const std::string urdf = read_file(share("mobile_manipulator_description") + "/urdf/mobile_manipulator.urdf");
  const auto payload = nlohmann::ordered_json::parse(read_file(share("mobile_manipulator_control") + "/config/qualified_payload.json"));
  mmm::CollisionConfig config;
  config.self_rows = true;
  config.self_links = {"forearm_link", "shoulder_pan_link", "upper_arm_link", "wrist_1_link"};
  return mmm::CollisionModel(mg::load_primitives(urdf, mg::payload_from_json(payload)), config);
}
const mmp::Pose2 kYard{-5.0, -5.5, 0.0};  // the open delivery yard: nothing within 3 m

bool robot(const std::string & geom) { return geom.rfind("robot/", 0) == 0; }
// The robot-robot contacts of the plant reset at q.
std::vector<mmp::Contact> self_contacts(mmp::Plant & plant, const mmp::Vec6 & q)
{
  plant.reset({}, kYard, q, 1);
  std::vector<mmp::Contact> out;
  for (const auto & c : plant.ground_truth().contacts)
    if (robot(c.robot_geom) && robot(c.other_geom)) out.push_back(c);
  return out;
}
}  // namespace

TEST(SelfContacts, QualifiedPosesAreContactFree)
{
  mmp::Plant plant(profile(), share("mobile_manipulator_plant") + "/models/site_v2.xml", mmp::PlantMode::Ideal);
  ASSERT_GE(profile().poses.size(), 5u);
  for (const auto & [name, q] : profile().poses) {
    const auto contacts = self_contacts(plant, q);
    EXPECT_TRUE(contacts.empty()) << name << ": " << (contacts.empty() ? "" : contacts.front().robot_geom + " / " + contacts.front().other_geom);
    EXPECT_GT(plant.ground_truth().min_self_clearance_m, 0.0) << name;
  }
}

TEST(SelfContacts, ThePanelInAnArmLinkIsAContact)
{
  // a pose where B5's own model has the panel 2 cm or more inside one of its self links (found by a seeded search)
  const mmm::CollisionModel b5 = b5_model();
  std::mt19937 rng(5);
  const double lo[6] = {-2.9, -1.7, -2.3, -3.1, -2.0, -3.1}, hi[6] = {2.9, 1.7, 2.3, 3.1, 1.7, 3.1};
  mmm::State x = mmm::State::Zero();
  std::optional<mmm::NearestPair> inside;
  for (int k = 0; k < 20000 && !inside; ++k) {
    for (int j = 0; j < 6; ++j) x(3 + j) = std::uniform_real_distribution<double>(lo[j], hi[j])(rng);
    const auto self = b5.nearest_self(x);
    if (self && self->distance < -0.02) inside = self;
  }
  ASSERT_TRUE(inside.has_value()) << "no such pose found";
  mmp::Plant plant(profile(), share("mobile_manipulator_plant") + "/models/site_v2.xml", mmp::PlantMode::Ideal);
  const auto contacts = self_contacts(plant, x.tail<6>());
  ASSERT_FALSE(contacts.empty()) << "the panel inside " << inside->obstacle << " (" << inside->distance << " m) is not a contact";
  const std::string link = "robot/" + inside->obstacle.substr(0, inside->obstacle.size() - std::string("_link").size()) + "_collision";
  EXPECT_TRUE(std::any_of(contacts.begin(), contacts.end(), [&](const mmp::Contact & c) {
    return (c.robot_geom == "robot/panel" && c.other_geom == link) || (c.robot_geom == link && c.other_geom == "robot/panel");
  })) << link;
  EXPECT_LT(plant.ground_truth().min_self_clearance_m, 0.0);
}

TEST(SelfContacts, AnArmLinkInTheBaseIsAContact)
{
  // some pose drives a distal arm link into a base geom; the plant must report it (seeded search over the bounds)
  mmp::Plant plant(profile(), share("mobile_manipulator_plant") + "/models/site_v2.xml", mmp::PlantMode::Ideal);
  std::mt19937 rng(11);
  const double lo[6] = {-2.9, -1.7, -2.3, -3.1, -2.0, -3.1}, hi[6] = {2.9, 1.7, 2.3, 3.1, 1.7, 3.1};
  const std::vector<std::string> base = {"robot/base_chassis_collision", "robot/arm_mount_collision",
                                         "robot/front_left_wheel_collision", "robot/front_right_wheel_collision",
                                         "robot/rear_left_wheel_collision", "robot/rear_right_wheel_collision"};
  const auto is_base = [&](const std::string & g) { return std::find(base.begin(), base.end(), g) != base.end(); };
  bool found = false;
  for (int k = 0; k < 400 && !found; ++k) {
    mmp::Vec6 q;
    for (int j = 0; j < 6; ++j) q(j) = std::uniform_real_distribution<double>(lo[j], hi[j])(rng);
    for (const auto & c : self_contacts(plant, q))
      found |= c.robot_geom != "robot/panel" && c.other_geom != "robot/panel" && (is_base(c.robot_geom) != is_base(c.other_geom));
  }
  EXPECT_TRUE(found) << "no arm-against-base contact in 400 random poses";
}
