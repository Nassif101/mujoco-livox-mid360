// The MuJoCo sensor plugin, loaded from the build tree as an application would load it.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <clocale>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <optional>
#include <stdexcept>
#include <memory>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

namespace
{
[[maybe_unused]] const bool kLoaded = [] {
  mj_loadPluginLibrary(MID360_PLUGIN_PATH);
  return true;
}();

std::string scene_text()
{
  std::ifstream in(MID360_TEST_DATA "/scene.xml");
  std::stringstream buffer;
  buffer << in.rdbuf();
  return buffer.str();
}

// scene.xml with lidars on the given sites, each with its config entries ("key", "value").
std::string with_lidars(const std::vector<std::pair<std::string, std::vector<std::pair<std::string, std::string>>>> & lidars,
                        const std::string & extra_worldbody = "")
{
  std::string xml = scene_text();
  std::string sensors = "<sensor>";
  int n = 0;
  for (const auto & [site, config] : lidars) {
    sensors += "<plugin name=\"mid360_" + std::to_string(n++) +
               "\" plugin=\"mujoco_livox_mid360.lidar\" objtype=\"site\" objname=\"" + site + "\">";
    for (const auto & [key, value] : config) sensors += "<config key=\"" + key + "\" value=\"" + value + "\"/>";
    sensors += "</plugin>";
  }
  sensors += "</sensor>";
  const std::string block = "<extension><plugin plugin=\"mujoco_livox_mid360.lidar\"/></extension>" + sensors;
  xml.insert(xml.rfind("</mujoco>"), block);
  if (!extra_worldbody.empty()) xml.insert(xml.rfind("</worldbody>"), extra_worldbody);
  return xml;
}

struct Model
{
  mjModel * m = nullptr;
  mjData * d = nullptr;
  explicit Model(const std::string & xml)
  {
    char error[1000] = "";
    mjSpec * spec = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof error);
    if (!spec) throw std::runtime_error(error);
    m = mj_compile(spec, nullptr);
    const std::string compile_error = m ? "" : mjs_getError(spec);
    mj_deleteSpec(spec);
    if (!m) throw std::runtime_error("compile failed: " + compile_error);
    d = mj_makeData(m);
  }
  ~Model()
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  const mjtNum * data(int sensor = 0) const { return d->sensordata + m->sensor_adr[sensor]; }
  // steps with mj_forward at t = k * dt, k = 0 .. steps (the plugin computes at the current time)
  void run(int steps, double dt = 0.002, const std::function<void(int)> & each = {})
  {
    for (int k = 0; k <= steps; ++k) {
      d->time = k * dt;
      mj_forward(m, d);
      if (each) each(k);
    }
  }
};
// The compile error for `xml`, or "" when it compiles.
std::string compile_error(const std::string & xml)
{
  try {
    Model model(xml);
  } catch (const std::runtime_error & error) {
    return error.what();
  }
  return "";
}

// A library lidar with `p` stepped as Model::run steps the plugin: its latest scan.
std::optional<mid360::Scan> library_scan(Model & model, mid360::LidarParams p, uint64_t seed, int steps)
{
  mid360::Lidar lidar(p, mid360::load_pattern(MID360_PATTERN_BIN));
  std::optional<mid360::Scan> scan;
  model.run(steps, 0.002, [&](int k) {
    if (k == 0) {
      lidar.attach(model.m, model.d, seed, 0.0);
    } else {
      lidar.advance(model.m, model.d, k * 0.002);
      while (auto s = lidar.take_scan()) scan = s;
    }
  });
  return scan;
}

// The sensor's data equals the scan.
void expect_data_is(const mjtNum * s, const mid360::Scan & scan)
{
  ASSERT_EQ(static_cast<size_t>(s[3]), scan.points.size());
  EXPECT_EQ(s[0], scan.scan);
  EXPECT_EQ(s[1], scan.t_start);
  EXPECT_EQ(s[2], scan.t_end);
  for (size_t i = 0; i < scan.points.size(); ++i) {
    const mjtNum * point = s + 4 + 5 * i;
    ASSERT_EQ(point[0], scan.points[i].x()) << i;
    ASSERT_EQ(point[1], scan.points[i].y()) << i;
    ASSERT_EQ(point[2], scan.points[i].z()) << i;
    ASSERT_EQ(point[3], scan.dt[i]) << i;
    ASSERT_EQ(point[4], scan.geom[i]) << i;
  }
}

// No scan yet: the header is -1, 0, 0, 0 and every slot empty (geom -1).
void expect_empty(const mjtNum * s, int capacity)
{
  EXPECT_EQ(s[0], -1.0);
  for (int i = 1; i < 4; ++i) EXPECT_EQ(s[i], 0.0) << "header " << i;
  for (int i = 0; i < capacity; ++i) ASSERT_EQ(s[4 + 5 * i + 4], -1.0) << "slot " << i;
}
}  // namespace

TEST(Plugin, PublishesAScan)
{
  Model model(with_lidars({{"lidar", {}}}));
  EXPECT_EQ(model.m->sensor_dim[0], 4 + 5 * 20000);
  model.run(75);  // 0.15 s
  const mjtNum * s = model.data();
  EXPECT_EQ(s[0], 0.0);              // scan 0
  EXPECT_NEAR(s[2] - s[1], 0.1, 1e-9);  // t_end - t_start
  EXPECT_GT(s[3], 1000.0);           // points
  // unused slots: zeros with geom -1
  const int n = static_cast<int>(s[3]);
  ASSERT_LT(n, 20000);
  EXPECT_EQ(s[4 + 5 * n + 4], -1.0);
  EXPECT_EQ(s[4 + 5 * 19999 + 4], -1.0);
}

TEST(Plugin, MatchesTheLibrary)
{
  Model model(with_lidars({{"lidar", {{"seed", "5"}}}}));
  mid360::LidarParams p;
  p.site = mj_name2id(model.m, mjOBJ_SITE, "lidar");
  const auto scan = library_scan(model, p, 5, 60);
  ASSERT_TRUE(scan);
  expect_data_is(model.data(), *scan);
}

TEST(Plugin, OtherAttributesMatchTheLibrary)
{
  // a pod inside a 0.3 m shell on its own body (excluded), next to a post 0.15 m away (inside the minimum range); every
  // attribute but the pattern and the tree set away from its default, and the same parameters in the library
  const std::string pod = R"(<body name="pod" mocap="true" pos="-2 2 1.2"><site name="pod"/>
    <geom name="shell" type="box" size="0.3 0.3 0.3" contype="0" conaffinity="0"/></body>
    <geom name="post" type="box" pos="-1.8 2 1.2" size="0.05 0.05 0.5"/>)";
  Model model(with_lidars({{"pod",
                            {{"points_per_scan", "3000"}, {"rate", "20"}, {"min_range", "0.35"}, {"max_range", "8"},
                             {"sigma", "0.05"}, {"dropout", "0.2"}, {"seed", "99"}, {"mode", "instant"},
                             {"exclude_parent_body", "true"}}}},
                          pod));
  mid360::LidarParams p;
  p.site = mj_name2id(model.m, mjOBJ_SITE, "pod");
  p.points_per_scan = 3000;
  p.rate_hz = 20;
  p.min_range_m = 0.35;
  p.max_range_m = 8;
  p.sigma_m = 0.05;
  p.dropout = 0.2;
  p.mode = mid360::ScanMode::Instant;
  p.exclude_body = mj_name2id(model.m, mjOBJ_BODY, "pod");
  const auto scan = library_scan(model, p, 99, 30);  // the 20 Hz scan completes at 0.05 s
  ASSERT_TRUE(scan);
  EXPECT_GT(scan->points.size(), 1000u);
  expect_data_is(model.data(), *scan);
  // the ranges the attributes allow, and neither the shell nor the post
  const int shell = mj_name2id(model.m, mjOBJ_GEOM, "shell");
  for (size_t i = 0; i < scan->points.size(); ++i) {
    ASSERT_NE(scan->geom[i], shell);
    const double r = scan->points[i].cast<double>().norm();
    ASSERT_TRUE(r > 0.35 && r < 8.0) << r;
  }
}

TEST(Plugin, ReadsItsAttributes)
{
  Model model(with_lidars({{"lidar",
                            {{"points_per_scan", "500"}, {"rate", "20"}, {"mode", "instant"}, {"sigma", "0"},
                             {"seed", "3"}, {"min_range", "0.5"}}}}));
  EXPECT_EQ(model.m->sensor_dim[0], 2504);
  model.run(30);  // 0.06 s: the 20 Hz instant scan completes at 0.05 s
  const mjtNum * s = model.data();
  EXPECT_NEAR(s[2], 0.05, 1e-9);
  ASSERT_GT(s[3], 0.0);
  for (int i = 0; i < static_cast<int>(s[3]); ++i) {
    const mjtNum * point = s + 4 + 5 * i;
    ASSERT_GT(std::sqrt(point[0] * point[0] + point[1] * point[1] + point[2] * point[2]), 0.5 - 1e-6) << i;
    ASSERT_EQ(point[3], 0.05f) << i;  // instant: every ray at the scan's end
  }
}

TEST(Plugin, BadAttributeFailsNamingIt)
{
  // MuJoCo runs the plugin's init while compiling: a bad attribute makes the model fail to compile, and the compile
  // error carries the plugin's message naming the attribute or the file.
  for (const auto & [key, value, named] : std::vector<std::tuple<std::string, std::string, std::string>>{
         {"mode", "burst", "mode"},
         {"pattern", "/no/such/pattern.bin", "/no/such/pattern.bin"},
         {"points_per_scan", "many", "points_per_scan"},
         {"tree", "always", "tree"},
         {"dropout", "1.5", "dropout"},
         {"points_per_scan", "100000000", "points_per_scan"},
         {"points_per_scan", "429496730", "points_per_scan"},
         {"rate", "0,5", "rate"}}) {
    std::string what;
    try {
      Model model(with_lidars({{"lidar", {{key, value}}}}));
    } catch (const std::runtime_error & error) {
      what = error.what();
    }
    EXPECT_NE(what.find("compile failed"), std::string::npos) << key << ": " << what;
    EXPECT_NE(what.find(named), std::string::npos) << key << ": " << what;
  }
}

TEST(Plugin, LoadFailsForSettingsThatCannotWork)
{
  // the tree on a model with a sphere among the static geoms
  auto what = compile_error(with_lidars({{"lidar", {{"tree", "on"}}}}, R"(<geom name="ball" type="sphere" pos="2 2 1" size="0.3"/>)"));
  EXPECT_NE(what.find("tree"), std::string::npos) << what;
  EXPECT_NE(what.find("ball"), std::string::npos) << what;
  // excluding the parent body of a site on the world body would hide every world geom
  what = compile_error(with_lidars({{"fixed", {{"exclude_parent_body", "true"}}}}, R"(<site name="fixed" pos="0 0 1"/>)"));
  EXPECT_NE(what.find("exclude_parent_body"), std::string::npos) << what;
  // MuJoCo's sensor cutoff would clip the scan index, the times and the geom ids
  auto xml = with_lidars({{"lidar", {}}});
  xml.replace(xml.find("objname=\"lidar\">"), 16, "objname=\"lidar\" cutoff=\"1\">");
  what = compile_error(xml);
  EXPECT_NE(what.find("cutoff"), std::string::npos) << what;
}

TEST(Plugin, TwoLidars)
{
  Model model(with_lidars({{"lidar", {}}, {"second", {{"points_per_scan", "1000"}, {"rate", "20"}, {"seed", "4"}}}},
                          R"(<body name="mast" mocap="true" pos="2 -2 2"><site name="second"/></body>)"));
  EXPECT_EQ(model.m->sensor_dim[0], 4 + 5 * 20000);
  EXPECT_EQ(model.m->sensor_dim[1], 4 + 5 * 1000);
  mid360::LidarParams p;
  p.site = mj_name2id(model.m, mjOBJ_SITE, "second");
  p.points_per_scan = 1000;
  p.rate_hz = 20;
  const auto second = library_scan(model, p, 4, 60);  // the plugin steps along: both lidars run
  ASSERT_TRUE(second);
  expect_data_is(model.data(1), *second);
  EXPECT_EQ(model.data(0)[0], 0.0);  // the first: one 10 Hz scan by 0.12 s
  EXPECT_GT(model.data(0)[3], 1000.0);
}

TEST(Plugin, ResetRestarts)
{
  Model model(with_lidars({{"lidar", {}}}));
  model.run(130);  // two scans: the latest is scan 1
  EXPECT_EQ(model.data()[0], 1.0);
  mj_resetData(model.m, model.d);
  mj_forward(model.m, model.d);
  expect_empty(model.data(), 20000);
  model.run(60);
  EXPECT_EQ(model.data()[0], 0.0);  // scan 0 again
}

TEST(Plugin, ResetToALaterKeyframeRestarts)
{
  // a keyframe at t = 10: time goes forwards, so only the reset itself can restart the lidar
  auto xml = with_lidars({{"lidar", {}}});
  xml.insert(xml.rfind("</mujoco>"), R"(<keyframe><key name="later" time="10"/></keyframe>)");
  Model model(xml);
  model.run(130);
  mj_resetDataKeyframe(model.m, model.d, 0);
  for (int k = 0; k <= 60; ++k) {
    model.d->time = 10.0 + k * 0.002;
    mj_forward(model.m, model.d);
  }
  EXPECT_EQ(model.data()[0], 0.0);
  EXPECT_DOUBLE_EQ(model.data()[1], 10.0);
}

TEST(Plugin, TimeGoingBackwardsClearsTheData)
{
  // mj_setState does not hold the lidar (it has no MuJoCo state): setting the time back restarts it, and the data of
  // the abandoned run is gone
  Model model(with_lidars({{"lidar", {}}}));
  model.run(130);
  ASSERT_GT(model.data()[3], 0.0);
  model.d->time = 0.0;
  mj_forward(model.m, model.d);
  expect_empty(model.data(), 20000);
}

TEST(Plugin, TimeJumpingForwardRestarts)
{
  // the state set to a later time mid-scan (a replay, rollouts from states at other times): a new run from there, as a
  // fresh mjData would start, not one scan across the gap
  Model model(with_lidars({{"lidar", {}}}));
  model.run(25);  // mid-scan at 0.05 s
  model.d->time = 5.0;
  mj_forward(model.m, model.d);
  expect_empty(model.data(), 20000);
  for (int k = 1; k <= 60; ++k) {
    model.d->time = 5.0 + k * 0.002;
    mj_forward(model.m, model.d);
  }
  EXPECT_EQ(model.data()[0], 0.0);
  EXPECT_DOUBLE_EQ(model.data()[1], 5.0);
}

TEST(Plugin, ATimestepAsLongAsThePeriodIsNoJump)
{
  // rate 500 Hz with the 2 ms timestep, far from time zero: one step's rounded length can exceed the timestep, and it
  // must not count as a jump
  Model model(with_lidars({{"lidar", {{"rate", "500"}, {"points_per_scan", "100"}}}}));
  model.d->time = 140000.0;
  for (int k = 0; k < 20; ++k) mj_step(model.m, model.d);
  EXPECT_GE(model.data()[0], 10.0);
}

TEST(Plugin, AJumpForwardWarnsOnce)
{
  static int warnings = 0;
  warnings = 0;
  mju_user_warning = [](const char *) { ++warnings; };
  Model model(with_lidars({{"lidar", {}}}));
  model.run(25);
  for (const double t : {5.0, 9.0}) {
    model.d->time = t;
    mj_forward(model.m, model.d);
  }
  mju_user_warning = nullptr;
  EXPECT_EQ(warnings, 1);
}

TEST(Plugin, CopyContinues)
{
  Model model(with_lidars({{"lidar", {}}}));
  model.run(30);  // mid-scan
  mjData * copy = mj_copyData(nullptr, model.m, model.d);
  for (int k = 31; k <= 80; ++k) {
    model.d->time = copy->time = k * 0.002;
    mj_forward(model.m, model.d);
    mj_forward(model.m, copy);
  }
  const int dim = model.m->sensor_dim[0];
  const mjtNum *a = model.data(), *b = copy->sensordata + model.m->sensor_adr[0];
  EXPECT_GT(a[3], 0.0);
  for (int i = 0; i < dim; ++i) ASSERT_EQ(a[i], b[i]) << i;
  mj_deleteData(copy);
}

TEST(Plugin, CopyIntoExistingDataAndOntoItself)
{
  Model model(with_lidars({{"lidar", {}}}));
  mjData * other = mj_makeData(model.m);
  model.run(30);
  mj_copyData(other, model.m, model.d);
  mj_copyData(model.d, model.m, model.d);
  for (int k = 31; k <= 80; ++k) {
    model.d->time = other->time = k * 0.002;
    mj_forward(model.m, model.d);
    mj_forward(model.m, other);
  }
  const mjtNum *a = model.data(), *b = other->sensordata + model.m->sensor_adr[0];
  EXPECT_GT(a[3], 0.0);
  for (int i = 0; i < model.m->sensor_dim[0]; ++i) ASSERT_EQ(a[i], b[i]) << i;
  mj_deleteData(other);
}

TEST(Plugin, VisualizeLeavesRoomForTheModel)
{
  Model model(with_lidars({{"lidar", {}}}));
  mjvScene scene;
  mjv_defaultScene(&scene);
  mjv_makeScene(model.m, &scene, 200);
  mjvOption option;
  mjv_defaultOption(&option);
  mjvCamera camera;
  mjv_defaultCamera(&camera);
  mjvPerturb perturb;
  mjv_defaultPerturb(&perturb);
  model.run(60);
  const auto count = [&] {
    int points = 0, model_geoms = 0;
    for (int i = 0; i < scene.ngeom; ++i) {
      const mjvGeom & g = scene.geoms[i];
      if (g.type == mjGEOM_SPHERE && g.category == mjCAT_DECOR) {
        ++points;
        EXPECT_EQ(g.objtype, mjOBJ_UNKNOWN);  // as MuJoCo's own sensor plugins mark theirs, nothing left from before
        EXPECT_EQ(g.objid, 0);                // the sensor's id
      } else if (g.objtype == mjOBJ_GEOM) {
        ++model_geoms;
      }
    }
    return std::make_pair(points, model_geoms);
  };
  option.flags[mjVIS_RANGEFINDER] = 0;
  mjv_updateScene(model.m, model.d, &option, &perturb, &camera, mjCAT_ALL, &scene);
  EXPECT_EQ(count().first, 0);
  option.flags[mjVIS_RANGEFINDER] = 1;
  mjv_updateScene(model.m, model.d, &option, &perturb, &camera, mjCAT_ALL, &scene);
  const auto [points, model_geoms] = count();
  EXPECT_GT(points, 0);
  EXPECT_LE(points, 100);  // at most half the scene
  EXPECT_EQ(model_geoms, model.m->ngeom);
  mjv_freeScene(&scene);
}

TEST(Plugin, NumbersIgnoreTheLocale)
{
  if (!std::setlocale(LC_NUMERIC, "de_DE.UTF-8") && !std::setlocale(LC_NUMERIC, "de_DE")) {
    if (std::getenv("MID360_REQUIRE_LOCALE")) FAIL() << "MID360_REQUIRE_LOCALE is set, but there is no German locale";
    GTEST_SKIP() << "no German locale here";
  }
  const auto what = compile_error(with_lidars({{"lidar", {{"rate", "12.5"}}}}));
  std::setlocale(LC_NUMERIC, "C");
  EXPECT_EQ(what, "");
}

TEST(Plugin, TheExampleRuns)
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(MID360_EXAMPLES "/warehouse.xml", nullptr, error, sizeof error);
  ASSERT_NE(m, nullptr) << error;
  mjData * d = mj_makeData(m);
  while (d->time < 0.25) mj_step(m, d);
  const mjtNum * s = d->sensordata + m->sensor_adr[0];
  EXPECT_GE(s[0], 1.0);         // two scans done: the latest is scan 1
  EXPECT_GT(s[3], 3000.0);      // two walls, no roof: the upward rays escape
  EXPECT_NE(d->qpos[0], 0.0);   // the crate slides
  // the lidar sees the moving crate (MuJoCo's casting) and the ramp, not only the shelves and walls
  int crate = 0, ramp = 0;
  for (int i = 0; i < static_cast<int>(s[3]); ++i) {
    crate += s[4 + 5 * i + 4] == mj_name2id(m, mjOBJ_GEOM, "crate");
    ramp += s[4 + 5 * i + 4] == mj_name2id(m, mjOBJ_GEOM, "ramp");
  }
  EXPECT_GT(crate, 0);
  EXPECT_GT(ramp, 0);
  mj_deleteData(d);
  mj_deleteModel(m);
}
