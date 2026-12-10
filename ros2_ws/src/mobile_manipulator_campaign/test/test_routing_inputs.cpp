#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include "mobile_manipulator_campaign/routing_inputs.hpp"

namespace mc=mobile_manipulator_campaign;
namespace mr=mobile_manipulator_routing;
namespace fs=std::filesystem;
namespace
{
std::string read(const fs::path & path)
{
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("fixture input missing");
  std::ostringstream value; value<<stream.rdbuf(); return value.str();
}
const fs::path packages=PACKAGES_SOURCE;
const auto navigation=packages/"mobile_manipulator_navigation";
const auto primitives=packages/"mobile_manipulator_routing/data/diff_5cm.json";
std::string robot() { return read(packages/"mobile_manipulator_description/urdf/mobile_manipulator.urdf"); }
nlohmann::ordered_json payload()
{
  return nlohmann::ordered_json::parse(read(packages/"mobile_manipulator_control/config/qualified_payload.json"));
}
struct MapFixture
{
  fs::path root=fs::temp_directory_path()/
    ("mm-routing-inputs-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  MapFixture()
  {
    if (!fs::create_directory(root)) throw std::runtime_error("cannot create test map directory");
    std::ofstream image(root/"map.pgm",std::ios::binary);
    image<<"P5\n60 60\n255\n";
    const std::string white(3600,char(255)); image.write(white.data(),white.size()); image.close();
    std::ofstream(root/"map.yaml")<<"image: map.pgm\nmode: trinary\nresolution: 0.05\n"
      "origin: [-1.5, -1.5, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
  }
  ~MapFixture() { std::error_code ignored; fs::remove_all(root,ignored); }
};
}

TEST(RoutingInputs, UsesBaseGeometryAndFingerprintsTheActualV2Inputs)
{
  const auto inputs=mc::load_routing_inputs(navigation.string(),robot(),payload(),"",primitives.string());
  EXPECT_EQ(inputs.grid->width(),1000);
  EXPECT_EQ(inputs.grid->height(),800);
  EXPECT_DOUBLE_EQ(inputs.grid->resolution(),0.05);
  ASSERT_GE(inputs.footprint.size(),4u);
  double xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
  for (const auto & p:inputs.footprint) {
    xmin=std::min(xmin,p.x); xmax=std::max(xmax,p.x);
    ymin=std::min(ymin,p.y); ymax=std::max(ymax,p.y);
  }
  EXPECT_GT(xmax-xmin,0.85);
  EXPECT_LT(xmax-xmin,1.1);
  EXPECT_GT(ymax-ymin,0.7);
  EXPECT_LT(ymax-ymin,1.0);  // the 1.24 m wide carry/home payload footprint is excluded
  EXPECT_EQ(inputs.metadata.at("primitive_sha256"),"105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9");
  EXPECT_EQ(inputs.metadata.at("known_additions").size(),0u);
  EXPECT_EQ(inputs.metadata.at("map_yaml_sha256").get<std::string>().size(),64u);
  EXPECT_DOUBLE_EQ(inputs.metadata.at("geometry_padding_m"),0.02);
  EXPECT_DOUBLE_EQ(inputs.metadata.at("map_padding_m"),0.01);
}

TEST(RoutingInputs, TheSweptValidationUsesTheGeometricPaddingOnly)
{
  // Spec 2 Amendment 3 (user, 2026-11-19): Smac checks its poses with the costmap's footprint_padding added; the swept
  // validation between them checks the hull with the geometric padding only, the polygon the costmap is configured
  // with. With both paddings, the checker's cell dilation rejected Task 13's clear store_room seed 4 route.
  const auto inputs=mc::load_routing_inputs(navigation.string(),robot(),payload(),"",primitives.string());
  ASSERT_EQ(inputs.footprint.size(),inputs.costmap_footprint.size());
  for (std::size_t i=0;i<inputs.footprint.size();++i) {
    EXPECT_DOUBLE_EQ(inputs.footprint[i].x,inputs.costmap_footprint[i].x);
    EXPECT_DOUBLE_EQ(inputs.footprint[i].y,inputs.costmap_footprint[i].y);
  }
  EXPECT_EQ(inputs.metadata.at("validation_footprint"),"geometry_padding");
}

TEST(RoutingInputs, AddsOnlyExplicitKnownGeometryInTheBaseHeightBand)
{
  MapFixture map;
  mobile_manipulator_navigation::Box low{"known",{0,0,0.2},{0.2,0.2,0.4},0.0};
  auto high=low; high.name="overhead"; high.center={0.5,0.5,2.0};
  const auto empty=mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string());
  EXPECT_FALSE(empty.grid->blocked(30,30));
  const auto added=mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),{low,high});
  EXPECT_TRUE(added.grid->blocked(30,30));
  EXPECT_FALSE(added.grid->blocked(40,40));
  EXPECT_GT(added.grid->revision(),empty.grid->revision());
  // Perception Task 0-1 review M1: a box outside the band adds nothing: the grid, its revision and the fingerprint's
  // known_additions are those of the map alone (a lattice run under an overhead beam is unchanged byte for byte)
  const auto overhead=mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),{high});
  EXPECT_EQ(overhead.grid->revision(),empty.grid->revision());
  EXPECT_TRUE(overhead.metadata.at("known_additions").empty());
  EXPECT_EQ(overhead.metadata,empty.metadata);
  ASSERT_EQ(added.metadata.at("known_additions").size(),1u);
  EXPECT_EQ(added.metadata.at("known_additions")[0].at("name"),"known");
  low.center.x()=std::numeric_limits<double>::infinity();
  EXPECT_THROW(mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),{low}),std::invalid_argument);
}

TEST(RoutingInputs, RejectsStaleExportMetadata)
{
  MapFixture map;
  std::ofstream(map.root/"map.metadata.json")<<"{\"pgmSha256\":\"wrong\"}";
  EXPECT_THROW(mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string()),std::invalid_argument);
}

TEST(RoutingInputs, LoadsApproachSettings)
{
  // passage approach, slice 1: R4's door, everything else the defaults
  const auto file=packages/"../../docs/experiments/review-fixes/approach_r4.json";
  const auto s=mc::load_approach_settings(file.string());
  EXPECT_TRUE(s.enabled);
  ASSERT_EQ(s.given_passages.size(),1u);
  EXPECT_DOUBLE_EQ(s.given_passages[0].a.x,7.825);
  EXPECT_DOUBLE_EQ(s.given_passages[0].a.y,13.60);
  EXPECT_DOUBLE_EQ(s.given_passages[0].b.y,13.90);
  EXPECT_DOUBLE_EQ(s.given_passages[0].width_m,1.05);
  const mr::ApproachSettings defaults;
  EXPECT_EQ(s.run_in_m,defaults.run_in_m);
  EXPECT_EQ(s.run_in_steps_m,defaults.run_in_steps_m);
  EXPECT_EQ(s.run_out_m,defaults.run_out_m);
  EXPECT_EQ(s.run_out_steps_m,defaults.run_out_steps_m);
  EXPECT_EQ(s.narrow_width_m,defaults.narrow_width_m);
  EXPECT_EQ(s.detour_m,defaults.detour_m);
  EXPECT_EQ(s.max_passages,defaults.max_passages);
  EXPECT_EQ(s.leg_iterations,defaults.leg_iterations);
  // every key, and the settings as a run records them, read back to the same
  MapFixture fixture;
  const auto all=fixture.root/"all.json";
  std::ofstream(all)<<R"({"enabled": true, "narrow_width_m": 1.1, "run_in_m": 0.7, "run_in_steps_m": [0.6], "run_out_m": 0.4,
    "run_out_steps_m": [], "detour_m": 2.0, "max_passages": 2, "leg_iterations": 9000,
    "given_passages": [{"a": [1, 2], "b": [1, 2.5], "width_m": 0.9}]})";
  const auto t=mc::load_approach_settings(all.string());
  EXPECT_EQ(t.narrow_width_m,1.1);
  EXPECT_EQ(t.run_in_m,0.7);
  EXPECT_EQ(t.run_in_steps_m,std::vector<double>{0.6});
  EXPECT_EQ(t.run_out_m,0.4);
  EXPECT_TRUE(t.run_out_steps_m.empty());
  EXPECT_EQ(t.detour_m,2.0);
  EXPECT_EQ(t.max_passages,2);
  EXPECT_EQ(t.leg_iterations,9000);
  const auto written=fixture.root/"written.json";
  std::ofstream(written)<<mc::approach_metadata(t).dump();
  EXPECT_EQ(mc::approach_metadata(mc::load_approach_settings(written.string())),mc::approach_metadata(t));
}

TEST(RoutingInputs, RejectsAMalformedApproachFile)
{
  MapFixture fixture;
  const auto file=fixture.root/"approach.json";
  const auto rejects=[&](const std::string & text) {
    std::ofstream(file)<<text;
    EXPECT_THROW(mc::load_approach_settings(file.string()),std::invalid_argument) << text;
  };
  rejects(R"({"enabled": true, "run_in": 0.7})");  // an unknown key
  rejects(R"({"enabled": true, "run_in_m": "x"})");
  rejects(R"({"enabled": 1})");
  rejects(R"({"given_passages": []})");  // `enabled` is said, so that a file cannot switch nothing on unnoticed
  rejects(R"({"enabled": true, "leg_iterations": 4294967296})");
  rejects(R"({"enabled": true, "max_passages": -4294967295})");
  rejects(R"({"enabled": true, "max_passages": 1.5})");
  rejects(R"({"enabled": true, "run_in_steps_m": 0.5})");
  rejects(R"({"enabled": true, "given_passages": [{"a": [1, 2], "width_m": 1.0}]})");  // no b
  rejects(R"({"enabled": true, "given_passages": [{"a": [1, 2], "b": [1, 3, 0], "width_m": 1.0}]})");
  rejects(R"({"enabled": true, "given_passages": [{"a": [1, 2], "b": [1, 3], "width_m": 1.0, "name": "x"}]})");
  rejects(R"({"enabled": true, "given_passages": [{"a": [1, 2], "b": [1, 2], "width_m": 1.0}]})");  // no axis
  rejects(R"({"enabled": true, "run_in_m": -1})");
  rejects("[]");
  rejects("{");
  EXPECT_THROW(mc::load_approach_settings((fixture.root/"missing.json").string()),std::invalid_argument);
}

// Campaign revision Task 3 (design 5.1): a tilted box enters the route map with the floor projection of its part
// inside the band (0.02-0.60 m), nothing else of it.
TEST(RoutingInputs, ATiltedBoxMarksOnlyItsPartInsideTheBand)
{
  MapFixture map;
  const auto load=[&](const std::vector<mobile_manipulator_navigation::Box> & boxes) {
    return mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),boxes);
  };
  const auto empty=load({});
  // A 2.4 m beam along x, centre at 1.0 m, pitched 0.3 rad (its +x end down): its underside is below 0.60 m from
  // 1.03 m along the beam on, which is x 0.955 to 1.132 m on the floor (the map's columns 49 to 52; its row 30 is y 0).
  mobile_manipulator_navigation::Box beam{"beam",{0,0,1.0},{2.4,0.2,0.2},0.0,0.0,0.3};
  const auto tilted=load({beam});
  EXPECT_TRUE(tilted.grid->blocked(50,30));
  EXPECT_TRUE(tilted.grid->blocked(51,30));
  EXPECT_FALSE(tilted.grid->blocked(44,30));  // 0.2 m before the band's part: the beam is above the band there
  EXPECT_FALSE(tilted.grid->blocked(30,30));  // under the beam's middle
  EXPECT_FALSE(tilted.grid->blocked(8,30));   // under its high end
  EXPECT_FALSE(tilted.grid->blocked(50,22));  // beside it
  EXPECT_GT(tilted.grid->revision(),empty.grid->revision());
  // level at the same height it is above the band: the grid, its revision and the metadata are the map's alone
  beam.pitch=0.0;
  const auto level=load({beam});
  EXPECT_EQ(level.grid->revision(),empty.grid->revision());
  EXPECT_EQ(level.metadata,empty.metadata);
  // rolled 0.4 rad about its long axis it stays above the band too (its low edge at 0.87 m)
  beam.roll=0.4;
  EXPECT_EQ(load({beam}).grid->revision(),empty.grid->revision());
  // a tilted box wholly inside the band: its whole floor projection. A 0.4 m cube with its centre at 0.30 m, pitched
  // 0.6 rad, spans 0.2 (cos 0.6 + sin 0.6) = 0.278 m about its centre: z 0.022 to 0.578 m, and x +- 0.278 m on the
  // floor (columns 24 to 35; upright it would end at +- 0.2 m and leave columns 24 and 35 free; slice 1 review)
  const mobile_manipulator_navigation::Box cube{"cube",{0,0,0.30},{0.4,0.4,0.4},0.0,0.0,0.6};
  const auto low=load({cube});
  EXPECT_TRUE(low.grid->blocked(24,30));
  EXPECT_TRUE(low.grid->blocked(35,30));
  EXPECT_FALSE(low.grid->blocked(22,30));
  EXPECT_FALSE(low.grid->blocked(37,30));
  mobile_manipulator_navigation::Box upright=cube; upright.pitch=0.0;
  EXPECT_FALSE(load({upright}).grid->blocked(24,30));
  EXPECT_FALSE(load({upright}).grid->blocked(35,30));
  // a bad angle is refused as a bad yaw is
  mobile_manipulator_navigation::Box bad=cube; bad.roll=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(load({bad}),std::invalid_argument);
}

// The second whole-branch review's M2: a box counts as an addition (the grid's revision, the metadata's fingerprint)
// exactly when it marks a cell, also for a tilted box whose low edge touches the band's top within rounding; and a bad
// box is refused above the band as inside it.
TEST(RoutingInputs, ABoxCountsWhenItMarksACellAndABadBoxIsRefusedAboveTheBandToo)
{
  MapFixture map;
  const auto load=[&](const std::vector<mobile_manipulator_navigation::Box> & boxes) {
    return mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),boxes);
  };
  const auto empty=load({});
  mobile_manipulator_navigation::Box beam{"beam",{0,0,1.0},{2.4,0.2,0.2},0.0,0.0,0.3};
  double z=0.60+mobile_manipulator_navigation::half_extent(beam).z();  // its low edge at the band's top
  for (int k=0;k<4;++k) z=std::nextafter(z,0.0);
  for (int k=-4;k<=4;++k,z=std::nextafter(z,10.0)) {
    beam.center.z()=z;
    const auto in=load({beam});
    bool marked=false;
    for (int row=0;row<in.grid->height();++row)
      for (int col=0;col<in.grid->width();++col) marked=marked || in.grid->blocked(col,row)!=empty.grid->blocked(col,row);
    EXPECT_EQ(in.grid->revision()>empty.grid->revision(),marked) << k;
    EXPECT_EQ(in.metadata!=empty.metadata,marked) << k;
  }
  mobile_manipulator_navigation::Box high{"high",{0,0,2.0},{0.4,0.4,0.4},std::numeric_limits<double>::quiet_NaN()};
  EXPECT_THROW(load({high}),std::invalid_argument);  // a bad yaw
  high.yaw=0.0; high.size.x()=0.0;
  EXPECT_THROW(load({high}),std::invalid_argument);  // no size
  high.size.x()=0.4; high.pitch=std::numeric_limits<double>::infinity();
  EXPECT_THROW(load({high}),std::invalid_argument);  // a bad tilt
  high.pitch=0.0;
  EXPECT_EQ(load({high}).grid->revision(),empty.grid->revision());
}

TEST(RoutingInputs, AnUprightAdditionKeepsItsMetadata)
{
  MapFixture map;
  const mobile_manipulator_navigation::Box upright{"known",{0,0,0.2},{0.2,0.2,0.4},0.3};
  const mobile_manipulator_navigation::Box tilted{"cube",{0.8,0.8,0.26},{0.4,0.4,0.4},0.1,0.2,0.3};
  const auto inputs=mc::load_routing_inputs(navigation.string(),robot(),payload(),(map.root/"map.yaml").string(),primitives.string(),{upright,tilted});
  const auto & additions=inputs.metadata.at("known_additions");
  ASSERT_EQ(additions.size(),2u);
  // the fingerprint of an upright addition is what it was (a lattice run's resume check compares it)
  EXPECT_EQ(additions[0],(nlohmann::json{{"name","known"},{"center",{0.0,0.0,0.2}},{"size",{0.2,0.2,0.4}},{"yaw",0.3}}));
  EXPECT_EQ(additions[1].at("name"),"cube");
  EXPECT_DOUBLE_EQ(additions[1].at("yaw"),0.1);
  EXPECT_DOUBLE_EQ(additions[1].at("roll"),0.2);
  EXPECT_DOUBLE_EQ(additions[1].at("pitch"),0.3);
}
