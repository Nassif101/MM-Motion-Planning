#include "mobile_manipulator_navigation/scenario_spec.hpp"
#include "mobile_manipulator_navigation/known_world.hpp"
#include "mobile_manipulator_navigation/mission.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <tuple>

#include <Eigen/Core>

namespace mobile_manipulator_navigation
{
namespace
{
// The base occupies z 0.05-0.60 m; Unity's scenario_obstacle accepts z up to 2.5 m.
constexpr double kBaseBandTop = 0.60;
constexpr double kMaxObstacleZ = 2.5;
const std::set<std::string> kObstacleKeys = {"name", "x", "y", "size_x", "size_y", "height"};
const std::array<const char *, 3> kObstacleAngles = {"roll", "pitch", "yaw"};  // optional (campaign revision)
const std::set<std::string> kMoverKeys = {"name", "start", "end", "size_x", "size_y", "height",
                                          "speed_mps", "trigger_distance_m", "crossings"};

std::set<std::string> keys_of(const Json & object)
{
  std::set<std::string> keys;
  for (const auto & item : object.items()) keys.insert(item.key());
  return keys;
}

double round_to(double value, int digits)
{
  const double scale = std::pow(10.0, digits);
  return std::round(value * scale) / scale;
}

// Shortest decimal form, as Python prints floats.
std::string number_text(double value)
{
  return Json(value).dump();
}

struct Bounds
{
  double x_min, x_max, y_min, y_max;
};

Bounds bounds_of(const Polygon & polygon, double margin)
{
  Bounds b{polygon[0][0], polygon[0][0], polygon[0][1], polygon[0][1]};
  for (const auto & p : polygon) {
    b.x_min = std::min(b.x_min, p[0]);
    b.x_max = std::max(b.x_max, p[0]);
    b.y_min = std::min(b.y_min, p[1]);
    b.y_max = std::max(b.y_max, p[1]);
  }
  return {b.x_min - margin, b.x_max + margin, b.y_min - margin, b.y_max + margin};
}
// True when any point is within `clearance` of the footprint posed at `pose`.
bool near_footprint(const std::vector<std::array<double, 2>> & points, const Pose2 & pose, const Bounds & b)
{
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  for (const auto & [x, y] : points) {
    const double dx = x - pose[0], dy = y - pose[1];
    const double bx = c * dx + s * dy, by = -s * dx + c * dy;
    if (b.x_min <= bx && bx <= b.x_max && b.y_min <= by && by <= b.y_max) return true;
  }
  return false;
}

// Why the box points are not all in free map space (empty when they are).
std::string occupancy_problem(const StaticMap & map, const std::vector<std::array<double, 2>> & points)
{
  for (const auto & [x, y] : points) {
    const int col = static_cast<int>((x - map.origin_x) / map.resolution);
    const int row = static_cast<int>((y - map.origin_y) / map.resolution);
    if (!map.contains(col, row)) return "outside the map";
    if (map.value(col, row) != 254) {
      char where[96];
      std::snprintf(where, sizeof(where), "overlaps mapped obstacle or unknown space at (%.2f, %.2f)", x, y);
      return where;
    }
  }
  return "";
}

bool is_point(const Json & value)
{
  return value.is_array() && value.size() == 2 && value[0].is_number() && value[1].is_number();
}
}  // namespace

StaticMap read_map(const std::string & root, const std::string & site)
{
  const Json meta = load_yaml_file(root + "/maps/" + site + ".yaml");
  std::ifstream stream(root + "/maps/" + meta.at("image").get<std::string>(), std::ios::binary);
  if (!stream) throw std::runtime_error("Cannot read the static map image");
  std::string line;
  std::getline(stream, line);
  if (line.rfind("P5", 0) != 0) throw std::runtime_error("The static map is not a binary PGM");
  do {
    std::getline(stream, line);
  } while (line.rfind("#", 0) == 0);
  StaticMap map{meta.at("resolution").get<double>(), meta.at("origin")[0].get<double>(),
                meta.at("origin")[1].get<double>(), 0, 0, {}};
  std::istringstream(line) >> map.width >> map.height;
  std::getline(stream, line);  // maximum value
  map.pixels.assign(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
  if (map.pixels.size() < static_cast<size_t>(map.width) * map.height) {
    throw std::runtime_error("The static map image is truncated");
  }
  return map;
}

Polygon polygon_of(const Json & points)
{
  Polygon polygon;
  for (const auto & p : points) polygon.push_back({p[0].get<double>(), p[1].get<double>()});
  return polygon;
}

Pose2 pose_of(const Json & pose)
{
  return {pose[0].get<double>(), pose[1].get<double>(), pose[2].get<double>()};
}

FreeCheck start_is_free(const StaticMap & map, const Polygon & polygon, const Pose2 & pose, double margin)
{
  const Bounds b = bounds_of(polygon, margin);
  const double cos_yaw = std::cos(pose[2]), sin_yaw = std::sin(pose[2]);
  const double reach = std::hypot(std::max(std::abs(b.x_min), std::abs(b.x_max)),
                                  std::max(std::abs(b.y_min), std::abs(b.y_max)));
  Json blocked = Json::array();
  const int col0 = static_cast<int>((pose[0] - reach - map.origin_x) / map.resolution);
  const int row0 = static_cast<int>((pose[1] - reach - map.origin_y) / map.resolution);
  const int span = static_cast<int>(2 * reach / map.resolution) + 2;
  for (int col = col0; col < col0 + span; ++col) {
    for (int row = row0; row < row0 + span; ++row) {
      const double cx = map.origin_x + (col + 0.5) * map.resolution - pose[0];
      const double cy = map.origin_y + (row + 0.5) * map.resolution - pose[1];
      // Cell centre in the robot frame.
      const double bx = cos_yaw * cx + sin_yaw * cy, by = -sin_yaw * cx + cos_yaw * cy;
      if (!(b.x_min <= bx && bx <= b.x_max && b.y_min <= by && by <= b.y_max)) continue;
      if (!map.contains(col, row)) {
        blocked.push_back({col, row, "outside map"});
        continue;
      }
      const int value = map.value(col, row);
      if (value != 254) {  // trinary map: 254 free, 0 occupied, 205 unknown
        blocked.push_back({round_to(cx + pose[0], 3), round_to(cy + pose[1], 3), value});
      }
    }
  }
  const bool free = blocked.empty();
  Json first = Json::array();
  for (size_t i = 0; i < std::min<size_t>(10, blocked.size()); ++i) first.push_back(blocked[i]);
  return {free, first};
}

std::vector<std::array<double, 2>> box_points(const Json & obstacle, double spacing)
{
  const double size_x = obstacle.at("size_x").get<double>(), size_y = obstacle.at("size_y").get<double>();
  const double cx = obstacle.at("x").get<double>(), cy = obstacle.at("y").get<double>();
  const auto count = [&](double size) {return std::max(2, static_cast<int>(std::nearbyint(size / spacing)) + 1);};
  std::vector<std::array<double, 2>> points;
  if (obstacle.value("roll", 0.0) == 0.0 && obstacle.value("pitch", 0.0) == 0.0) {
    // Upright: the footprint's grid, as before roll and pitch existed (a box without yaw: the same numbers).
    const int nx = count(size_x), ny = count(size_y);
    const double x0 = cx - size_x / 2;
    const double y0 = cy - size_y / 2;
    for (int i = 0; i < nx; ++i) {
      for (int j = 0; j < ny; ++j) points.push_back({x0 + i * size_x / (nx - 1), y0 + j * size_y / (ny - 1)});
    }
    const double yaw = obstacle.value("yaw", 0.0);
    if (yaw != 0.0) {
      const double c = std::cos(yaw), s = std::sin(yaw);
      for (auto & point : points) {
        const double dx = point[0] - cx, dy = point[1] - cy;
        point = {cx + c * dx - s * dy, cy + s * dx + c * dy};
      }
    }
    return points;
  }
  // Tilted (campaign revision): the floor projection of the turned box, sampled on its six faces (the top and bottom
  // faces alone leave the span between them open when a tall box leans).
  const Box box{"", Eigen::Vector3d::Zero(), {size_x, size_y, obstacle.at("height").get<double>()},
                obstacle.value("yaw", 0.0), obstacle.value("roll", 0.0), obstacle.value("pitch", 0.0)};
  const Eigen::Matrix3d R = rotation(box);
  const Eigen::Vector3d half = box.size / 2.0;
  for (int axis = 0; axis < 3; ++axis) {
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    const int nu = count(box.size[u]), nv = count(box.size[v]);
    for (const double side : {-1.0, 1.0}) {
      for (int i = 0; i < nu; ++i) {
        for (int j = 0; j < nv; ++j) {
          Eigen::Vector3d local;
          local[axis] = side * half[axis];
          local[u] = -half[u] + i * box.size[u] / (nu - 1);
          local[v] = -half[v] + j * box.size[v] / (nv - 1);
          const Eigen::Vector3d world = R * local;
          points.push_back({cx + world.x(), cy + world.y()});
        }
      }
    }
  }
  return points;
}

std::vector<std::string> obstacle_problems(const StaticMap & map, const Json & scenario,
                                           const Polygon & polygon, double clearance)
{
  std::vector<std::string> problems;
  if (!scenario.contains("obstacles")) return problems;
  for (const auto & obstacle : scenario.at("obstacles")) {
    std::set<std::string> keys;
    for (const auto & item : obstacle.items()) {
      if (item.key() != "clearance_m" && item.key() != "z" && item.key() != "known") keys.insert(item.key());
    }
    for (const char * angle : kObstacleAngles) keys.erase(angle);
    if (keys != kObstacleKeys) {
      problems.push_back("obstacle needs exactly ['height', 'name', 'size_x', 'size_y', 'x', 'y'] "
                         "(optionally 'clearance_m', 'z', 'known', 'roll', 'pitch' and 'yaw'): " + obstacle.dump());
      continue;
    }
    // (Second whole-branch review M1) the name is a text and every number a finite number: a bad one is refused here
    // with the obstacle's name, not by an exception and not by a comparison that is false either way.
    if (!obstacle.at("name").is_string()) {
      problems.push_back("obstacle name must be a text: " + obstacle.dump());
      continue;
    }
    const std::string label = obstacle.at("name").get<std::string>();
    bool numbers_ok = true;
    for (const char * key : {"x", "y", "size_x", "size_y", "height", "z", "clearance_m"}) {
      if (!obstacle.contains(key)) continue;
      const Json & value = obstacle.at(key);
      numbers_ok = numbers_ok && value.is_number() && std::isfinite(value.get<double>());
    }
    if (!numbers_ok) {
      problems.push_back(label + ": x, y, z, the sizes, the height and clearance_m must be finite numbers");
      continue;
    }
    // Campaign revision: the box may be turned about its centre, fixed-axis roll, pitch, yaw (rad). The geometry
    // below needs the angles, so an obstacle with a bad one gets no further check.
    bool angles_ok = true;
    for (const char * angle : kObstacleAngles) {
      if (!obstacle.contains(angle)) continue;
      const Json & value = obstacle.at(angle);
      angles_ok = angles_ok && value.is_number() && std::isfinite(value.get<double>()) &&
        std::abs(value.get<double>()) <= M_PI;
    }
    if (!angles_ok) {
      problems.push_back(label + ": roll, pitch and yaw must be numbers in [-pi, pi] rad");
      continue;
    }
    // Perception: whether the obstacle is part of the known world (absent: known); read by the plant's perceived
    // condition only (mobile_manipulator_mpc::Scene::box_known).
    if (obstacle.contains("known") && !obstacle.at("known").is_boolean()) {
      problems.push_back(label + ": known must be true or false");
    }
    // The geometry below samples the box by its sizes and its height, so an obstacle with a bad size or z gets no
    // further check either (slice 1 review: a NaN or a huge height must not reach the outline).
    const double size_x = obstacle.at("size_x").get<double>(), size_y = obstacle.at("size_y").get<double>();
    const double height = obstacle.at("height").get<double>();
    const bool sizes_ok = 0 < size_x && size_x <= 5 && 0 < size_y && size_y <= 5 && 0 < height && height <= 3;
    if (!sizes_ok) problems.push_back(label + ": sizes must be in (0, 5] m and height in (0, 3] m");
    // z is the box bottom. At or above the top of the base band the box floats over the
    // route and only has to lie inside the map; below it, it must stand in free space.
    const double z = obstacle.value("z", 0.0);
    const bool z_ok = 0.0 <= z && z <= kMaxObstacleZ;
    if (!z_ok) problems.push_back(label + ": z must be in [0, " + number_text(kMaxObstacleZ) + "] m");
    if (!sizes_ok || !z_ok) continue;
    // A tilted box is judged by its lowest corner: it may not dip below the ground, and once that corner is inside
    // the band the whole floor projection must stand in free space.
    const Box box = scenario_box(obstacle);
    // (Second whole-branch review M1: a tilted box's lowest corner is computed, so it is compared to the nanometre;
    // turned half around, a box on the ground is not below it by the rounding of sin(pi). An upright box's is its z.)
    const double rounding = tilted(box) ? 1e-9 : 0.0;
    const double lowest = tilted(box) ? box.center.z() - half_extent(box).z() : z;
    if (tilted(box) && lowest < -rounding) {
      problems.push_back(label + ": a tilted box's lowest corner must not be below the ground");
    }
    const bool above_base_band = lowest >= kBaseBandTop - rounding;
    const auto points = box_points(obstacle);
    for (const auto & [x, y] : points) {
      const int col = static_cast<int>((x - map.origin_x) / map.resolution);
      const int row = static_cast<int>((y - map.origin_y) / map.resolution);
      if (!map.contains(col, row)) {
        problems.push_back(label + ": outside the map");
        break;
      }
      if (!above_base_band && map.value(col, row) != 254) {
        char where[64];
        std::snprintf(where, sizeof(where), "(%.2f, %.2f)", x, y);
        problems.push_back(label + ": overlaps mapped obstacle or unknown space at " + where);
        break;
      }
    }
    // A scenario may stand one obstacle closer to the robot on purpose (e.g. beside a
    // reconfiguration pose); it never overlaps the footprint.
    const double own_clearance = obstacle.value("clearance_m", clearance);
    if (own_clearance < 0.0) problems.push_back(label + ": clearance_m must not be negative");
    const Bounds b = bounds_of(polygon, std::max(own_clearance, 0.0));
    for (const char * which : {"start", "goal"}) {
      const Pose2 pose = pose_of(scenario.at(which));
      const double c = std::cos(pose[2]), s = std::sin(pose[2]);
      for (const auto & [x, y] : points) {
        const double dx = x - pose[0], dy = y - pose[1];
        const double bx = c * dx + s * dy, by = -s * dx + c * dy;
        if (b.x_min <= bx && bx <= b.x_max && b.y_min <= by && by <= b.y_max) {
          problems.push_back(label + ": within " + number_text(own_clearance) + " m of the " + which + " footprint");
          break;
        }
      }
    }
  }
  return problems;
}

std::vector<std::string> mover_problems(const StaticMap & map, const Json & scenario,
                                        const Polygon & polygon, double clearance)
{
  std::vector<std::string> problems;
  if (!scenario.contains("movers")) return problems;
  const Bounds bounds = bounds_of(polygon, clearance);
  for (const auto & mover : scenario.at("movers")) {
    std::set<std::string> keys = keys_of(mover);
    keys.erase("dwell_s");  // optional (phase 5C)
    if (keys != kMoverKeys) {
      problems.push_back("mover needs exactly ['crossings', 'end', 'height', 'name', 'size_x', 'size_y', "
                         "'speed_mps', 'start', 'trigger_distance_m'] and optionally 'dwell_s': " + mover.dump());
      continue;
    }
    const std::string label = mover.at("name").get<std::string>();
    if (!is_point(mover.at("start")) || !is_point(mover.at("end"))) {
      problems.push_back(label + ": start and end must be [x, y]");
      continue;
    }
    const double size_x = mover.at("size_x").get<double>(), size_y = mover.at("size_y").get<double>();
    const double height = mover.at("height").get<double>(), speed = mover.at("speed_mps").get<double>();
    const double trigger = mover.at("trigger_distance_m").get<double>();
    const Json & crossings = mover.at("crossings");
    if (!(0 < size_x && size_x <= 5 && 0 < size_y && size_y <= 5 && 0 < height && height <= 3)) {
      problems.push_back(label + ": sizes must be in (0, 5] m and height in (0, 3] m");
    }
    if (!(0 < speed && speed <= 2) || !(0 < trigger && trigger <= 20)) {
      problems.push_back(label + ": speed_mps must be in (0, 2] and trigger_distance_m in (0, 20]");
    }
    if (!crossings.is_number_integer() || crossings.get<int>() < 1 || crossings.get<int>() > 10) {
      problems.push_back(label + ": crossings must be an integer from 1 to 10");
      continue;
    }
    // phase 5C: the mover stands dwell_s at each end between crossings
    double dwell = 0.0;
    if (mover.contains("dwell_s")) {
      const Json & value = mover.at("dwell_s");
      if (!value.is_number() || !(value.get<double>() >= 0.0 && value.get<double>() <= 600.0)) {
        problems.push_back(label + ": dwell_s must be a number in [0, 600] s");
        continue;
      }
      dwell = value.get<double>();
    }
    const double sx = mover.at("start")[0].get<double>(), sy = mover.at("start")[1].get<double>();
    const double ex = mover.at("end")[0].get<double>(), ey = mover.at("end")[1].get<double>();
    const double length = std::hypot(ex - sx, ey - sy);
    if (!(length >= 0.1)) {
      problems.push_back(label + ": the segment must be at least 0.1 m long");
      continue;
    }
    const auto box_at = [&](double x, double y) {
      return box_points({{"x", x}, {"y", y}, {"size_x", size_x}, {"size_y", size_y}});
    };
    const int samples = static_cast<int>(std::ceil(length / 0.05));
    for (int i = 0; i <= samples; ++i) {
      const double u = static_cast<double>(i) / samples;
      const auto problem = occupancy_problem(map, box_at(sx + u * (ex - sx), sy + u * (ey - sy)));
      if (!problem.empty()) {
        problems.push_back(label + ": walked area " + problem);
        break;
      }
    }
    const bool returns = crossings.get<int>() % 2 == 0;
    std::vector<std::tuple<const char *, double, double>> rests = {
      std::tuple<const char *, double, double>{"waiting", sx, sy}, {"final", returns ? sx : ex, returns ? sy : ey}};
    if (dwell > 0.0 && crossings.get<int>() >= 2) rests.emplace_back("dwelling", ex, ey);  // the start is checked above
    for (const auto & [where, x, y] : rests) {
      for (const char * which : {"start", "goal"}) {
        if (near_footprint(box_at(x, y), pose_of(scenario.at(which)), bounds)) {
          problems.push_back(label + ": " + where + " position within " + number_text(clearance) + " m of the " +
                             which + " footprint");
        }
      }
    }
  }
  return problems;
}

MapExtent extent_of(const StaticMap & map)
{
  return {map.origin_x, map.origin_y, map.origin_x + map.width * map.resolution,
          map.origin_y + map.height * map.resolution};
}

std::string effective_site(const std::string & requested, const std::optional<std::string> & scenario_site)
{
  if (requested.empty()) return scenario_site.value_or(std::string(kDefaultSite));
  if (scenario_site && *scenario_site != requested) {
    throw InvalidScenario("Scenario site " + *scenario_site + " differs from site parameter " + requested);
  }
  return requested;
}

std::string site_boxes_file(const std::string & root, const std::string & site)
{
  return root + "/maps/" + site + ".boxes.yaml";
}

ScenarioConfig::ScenarioConfig(std::string root) : root_(std::move(root)) {}

Json ScenarioConfig::load(const std::string & config_name) const
{
  return load_yaml_file(root_ + "/config/" + config_name);
}

const StaticMap & ScenarioConfig::map(const std::string & site) const
{
  auto found = maps_.find(site);
  if (found == maps_.end()) found = maps_.emplace(site, read_map(root_, site)).first;
  return found->second;
}

std::map<std::string, ScenarioConfig::Entry> ScenarioConfig::index() const
{
  std::vector<std::string> files;
  for (const auto & entry : std::filesystem::directory_iterator(root_ + "/config")) {
    const std::string file = entry.path().filename().string();
    if (file.rfind("scenarios", 0) == 0 && entry.path().extension() == ".yaml") files.push_back(file);
  }
  std::sort(files.begin(), files.end());
  std::map<std::string, Entry> entries;
  for (const auto & file : files) {
    const Json content = load(file);
    const std::string site = content.value("site", std::string(kDefaultSite));
    for (const auto & item : content.at("scenarios").items()) {
      const auto added = entries.emplace(item.key(), Entry{file, site, item.value()});
      if (!added.second) {
        throw InvalidScenario("Scenario '" + item.key() + "' is defined in " + added.first->second.file +
                              " and " + file);
      }
    }
  }
  return entries;
}

std::vector<std::string> ScenarioConfig::names() const
{
  std::vector<std::string> names;
  for (const auto & entry : index()) names.push_back(entry.first);  // std::map is sorted
  return names;
}

std::vector<std::string> ScenarioConfig::names(const std::string & site) const
{
  std::vector<std::string> names;
  for (const auto & entry : index()) {
    if (entry.second.site == site) names.push_back(entry.first);
  }
  return names;
}

std::string ScenarioConfig::site_of(const std::string & name) const
{
  const auto entries = index();
  const auto found = entries.find(name);
  if (found == entries.end()) throw UnknownScenario("Unknown scenario '" + name + "'");
  return found->second.site;
}

std::string ScenarioConfig::scene_of(const std::string & site) const
{
  std::ifstream stream(root_ + "/maps/" + site + ".metadata.json");
  if (!stream) throw std::runtime_error("Cannot read the metadata of site '" + site + "'");
  return Json::parse(stream).at("sourceScene").get<std::string>();
}

Json ScenarioConfig::resolve(const std::string & name, const std::optional<std::string> & arm_pose) const
{
  const auto entries = index();
  const auto found = entries.find(name);
  if (found == entries.end()) {
    std::string known;
    for (const auto & entry : entries) known += (known.empty() ? "" : ", ") + entry.first;
    throw UnknownScenario("Unknown scenario '" + name + "'; expected one of " + known);
  }
  const std::string site = found->second.site;
  const StaticMap & site_map = map(site);
  Json scenario = found->second.scenario;
  scenario["name"] = name;
  const Json profiles = load("footprint_profiles.yaml").at("profiles");
  if (arm_pose) {
    // Only a profile generated for a qualified arm pose of the same name (not base_only).
    if (!profiles.contains(*arm_pose) || !profiles.at(*arm_pose).contains("arm_pose") ||
        profiles.at(*arm_pose).at("arm_pose") != *arm_pose) {
      throw InvalidScenario(name + ": arm pose override '" + *arm_pose +
                            "' has no footprint profile of that name describing it");
    }
    scenario["arm_pose"] = *arm_pose;
    scenario["footprint_profile"] = *arm_pose;
  }
  const std::string profile_name = scenario.at("footprint_profile").get<std::string>();
  if (!profiles.contains(profile_name)) throw UnknownScenario("Unknown footprint profile '" + profile_name + "'");
  const Json & profile = profiles.at(profile_name);
  if (profile.at("arm_pose") != scenario.at("arm_pose")) {
    throw InvalidScenario(name + ": footprint profile " + profile_name + " describes arm pose " +
                          profile.at("arm_pose").get<std::string>() + ", not " +
                          scenario.at("arm_pose").get<std::string>());
  }
  const Polygon polygon = polygon_of(profile.at("polygon"));
  const FreeCheck start = start_is_free(site_map, polygon, pose_of(scenario.at("start")));
  const FreeCheck goal = start_is_free(site_map, polygon, pose_of(scenario.at("goal")));
  const auto task = scenario.at("task").get<std::string>();
  if ((task == "navigate_to_pose" || task == "mission") &&
      (!scenario.contains("timeout_s") || scenario.at("timeout_s").is_null() || scenario.at("timeout_s") == 0)) {
    throw InvalidScenario(name + ": " + task + " needs timeout_s");
  }
  auto problems = obstacle_problems(site_map, scenario, polygon);
  if (task == "mission") {
    const auto mission_issues = mission_problems(site_map, scenario, profiles);
    problems.insert(problems.end(), mission_issues.begin(), mission_issues.end());
  }
  const auto mover_issues = mover_problems(site_map, scenario, polygon);
  problems.insert(problems.end(), mover_issues.begin(), mover_issues.end());
  std::set<std::string> names;
  for (const char * kind : {"obstacles", "movers"}) {
    if (!scenario.contains(kind)) continue;
    for (const auto & item : scenario.at(kind)) {
      if (item.contains("name") && !names.insert(item.at("name").dump()).second) {
        problems.push_back("duplicate obstacle or mover name " + item.at("name").dump());
      }
    }
  }
  if (!problems.empty()) {
    std::string text = name + ": ";
    for (size_t i = 0; i < problems.size(); ++i) text += (i ? "; " : "") + problems[i];
    throw InvalidScenario(text);
  }
  Json blocked = start.blocked;
  for (const auto & cell : goal.blocked) blocked.push_back(cell);
  return {{"scenario", scenario}, {"polygon", profile.at("polygon")},
          {"start_free", start.free && goal.free}, {"blocked_cells", blocked},
          {"site", site}, {"scene", scene_of(site)}, {"disturbances", scenario.value("disturbances", false)}};
}
}  // namespace mobile_manipulator_navigation
