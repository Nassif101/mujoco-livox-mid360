// The MuJoCo sensor plugin, loaded from the build tree as an application would load it.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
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
  EXPECT_EQ(s[4 + 5 * n + 4], -1.0);
  EXPECT_EQ(s[4 + 5 * 19999 + 4], -1.0);
}

TEST(Plugin, MatchesTheLibrary)
{
  Model model(with_lidars({{"lidar", {{"seed", "5"}}}}));
  mid360::LidarParams p;
  p.site = mj_name2id(model.m, mjOBJ_SITE, "lidar");
  mid360::Lidar lidar(p, mid360::load_pattern(MID360_PATTERN_BIN));
  std::optional<mid360::Scan> scan;
  model.run(60, 0.002, [&](int k) {
    if (k == 0) {
      lidar.attach(model.m, model.d, 5, 0.0);
    } else {
      lidar.advance(model.m, model.d, k * 0.002, 0.002);
      if (auto s = lidar.take_scan()) scan = s;
    }
  });
  ASSERT_TRUE(scan);
  const mjtNum * s = model.data();
  ASSERT_EQ(static_cast<size_t>(s[3]), scan->points.size());
  EXPECT_EQ(s[1], scan->t_start);
  EXPECT_EQ(s[2], scan->t_end);
  for (size_t i = 0; i < scan->points.size(); ++i) {
    const mjtNum * point = s + 4 + 5 * i;
    ASSERT_EQ(point[0], scan->points[i].x()) << i;
    ASSERT_EQ(point[1], scan->points[i].y()) << i;
    ASSERT_EQ(point[2], scan->points[i].z()) << i;
    ASSERT_EQ(point[3], scan->dt[i]) << i;
    ASSERT_EQ(point[4], scan->geom[i]) << i;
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
         {"dropout", "1.5", "dropout"}}) {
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

TEST(Plugin, TwoLidars)
{
  Model model(with_lidars({{"lidar", {}}, {"second", {{"points_per_scan", "1000"}}}},
                          R"(<body name="mast" mocap="true" pos="2 -2 2"><site name="second"/></body>)"));
  EXPECT_EQ(model.m->sensor_dim[0], 4 + 5 * 20000);
  EXPECT_EQ(model.m->sensor_dim[1], 4 + 5 * 1000);
  model.run(60);
  const mjtNum *a = model.data(0), *b = model.data(1);
  ASSERT_GT(a[3], 0.0);
  ASSERT_GT(b[3], 0.0);
  EXPECT_NE(a[4], b[4]);  // different sites see different first points
}

TEST(Plugin, ResetRestarts)
{
  Model model(with_lidars({{"lidar", {}}}));
  model.run(130);  // two scans: the latest is scan 1
  EXPECT_EQ(model.data()[0], 1.0);
  mj_resetData(model.m, model.d);
  model.run(60);
  EXPECT_EQ(model.data()[0], 0.0);  // scan 0 again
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
