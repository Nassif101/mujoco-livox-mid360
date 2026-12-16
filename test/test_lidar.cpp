#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cmath>
#include <functional>
#include <limits>
#include <utility>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "mid360/lidar.hpp"
#include "mid360/noise.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace
{
const mid360::ScanPattern & pattern()
{
  static const auto p = mid360::load_pattern(MID360_PATTERN_BIN);
  return p;
}

// A model and its data, kinematics computed.
struct Scene
{
  mjModel * m = nullptr;
  mjData * d = nullptr;
  explicit Scene(const std::string & file = MID360_TEST_DATA "/scene.xml", bool is_xml_text = false)
  {
    char error[1000] = "";
    if (is_xml_text) {
      mjSpec * spec = mj_parseXMLString(file.c_str(), nullptr, error, sizeof error);
      m = spec ? mj_compile(spec, nullptr) : nullptr;
      mj_deleteSpec(spec);
    } else {
      m = mj_loadXML(file.c_str(), nullptr, error, sizeof error);
    }
    if (!m) throw std::runtime_error(error);
    d = mj_makeData(m);
    mj_forward(m, d);
  }
  ~Scene()
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  int site() const { return mj_name2id(m, mjOBJ_SITE, "lidar"); }
  int geom(const char * name) const { return mj_name2id(m, mjOBJ_GEOM, name); }
  // moves the mocap body `body` by (dx, dy, dz) and recomputes the kinematics
  void move(const char * body, double dx, double dy, double dz)
  {
    const int mocap = m->body_mocapid[mj_name2id(m, mjOBJ_BODY, body)];
    d->mocap_pos[3 * mocap] += dx;
    d->mocap_pos[3 * mocap + 1] += dy;
    d->mocap_pos[3 * mocap + 2] += dz;
    mj_fwdPosition(m, d);
  }
};

mid360::LidarParams params(const Scene & scene, double sigma = 0.0, mid360::ScanMode mode = mid360::ScanMode::Instant)
{
  mid360::LidarParams p;
  p.site = scene.site();
  p.sigma_m = sigma;
  p.mode = mode;
  return p;
}

// One instant scan cast at t0 + 0.1 (the scan's period).
mid360::Scan one_scan(mid360::Lidar & lidar, const Scene & scene, double t0 = 0.0)
{
  lidar.advance(scene.m, scene.d, t0 + 0.1);
  auto scan = lidar.take_scan();
  if (!scan) throw std::runtime_error("no scan");
  return *scan;
}

// The sensor inside a 0.1 m housing box on its own (mocap) body: every ray meets the housing's inside first, 0.05 to
// 0.087 m away.
constexpr const char * kHoused = R"(<mujoco><worldbody><geom name="ground" type="plane" size="0 0 0.05"/>
    <geom name="wall" type="box" pos="3 0 1" size="0.1 5 1"/>
    <body name="sensor" mocap="true" pos="0 0 1.2"><site name="lidar"/>
      <geom name="housing" type="box" size="0.05 0.05 0.05" contype="0" conaffinity="0"/></body></worldbody></mujoco>)";

// Scans `scene` once with the range rule and noise off (range (1 mm, 1 km), sigma 0) and once with `p` (same seed), and
// checks the rule: a ray returns if and only if its clean range c and its noisy range c + noise both lie strictly
// inside (min, max). Returns the rays dropped before the noise only (c outside, c + noise inside) and after it only.
std::pair<int, int> check_range_rule(const Scene & scene, const mid360::LidarParams & p)
{
  auto wide = p;
  wide.min_range_m = 0.001;
  wide.max_range_m = 1000.0;
  wide.sigma_m = 0.0;
  mid360::Lidar clean(wide, pattern()), ruled(p, pattern());
  clean.attach(scene.m, scene.d, 5);
  ruled.attach(scene.m, scene.d, 5);
  const auto a = one_scan(clean, scene), b = one_scan(ruled, scene);
  std::map<int, size_t> got;
  for (size_t i = 0; i < b.points.size(); ++i) got[b.ray[i]] = i;
  const float lo = static_cast<float>(p.min_range_m), hi = static_cast<float>(p.max_range_m);
  int before = 0, after = 0;
  size_t kept = 0;
  for (size_t i = 0; i < a.points.size(); ++i) {
    const float c = a.points[i].norm();
    const float n = c + mid360::range_noise(5u, 0u, a.ray[i], static_cast<float>(p.sigma_m));
    const bool clean_in = lo < c && c < hi, noisy_in = lo < n && n < hi;
    EXPECT_EQ(got.count(a.ray[i]) == 1, clean_in && noisy_in) << "ray " << a.ray[i] << ": " << c << " -> " << n;
    kept += clean_in && noisy_in;
    before += !clean_in && noisy_in;
    after += clean_in && !noisy_in;
  }
  EXPECT_EQ(b.points.size(), kept);
  return {before, after};
}

std::string what_of(const std::function<void()> & action)
{
  try {
    action();
  } catch (const std::exception & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(Lidar, WindowAdvancesPerScan)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene), pattern());
  lidar.attach(scene.m, scene.d, 1);
  const auto first = one_scan(lidar, scene, 0.0);
  const auto second = one_scan(lidar, scene, 0.1);
  EXPECT_EQ(first.scan, 0u);
  EXPECT_EQ(second.scan, 1u);
  EXPECT_EQ(second.rays, 20000);
  // point k of the second scan lies along pattern direction 20000 + ray (the site is aligned with the world)
  const size_t k = second.points.size() / 2;
  const Eigen::Vector3d along = second.points[k].cast<double>().normalized();
  EXPECT_NEAR(along.dot(pattern().directions[20000 + second.ray[k]]), 1.0, 1e-6);
}

TEST(Lidar, SweepCastsItsSliceEachStep)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene, 0.0, mid360::ScanMode::Sweep), pattern());
  lidar.attach(scene.m, scene.d, 1);
  for (int k = 1; k <= 25; ++k) lidar.advance(scene.m, scene.d, k * 0.002);
  EXPECT_FALSE(lidar.take_scan().has_value());
  for (int k = 26; k <= 50; ++k) lidar.advance(scene.m, scene.d, k * 0.002);
  const auto scan = lidar.take_scan();
  ASSERT_TRUE(scan.has_value());
  EXPECT_EQ(scan->rays, 20000);
  EXPECT_NEAR(scan->t_end - scan->t_start, 0.1, 1e-12);
  for (size_t i = 0; i < scan->points.size(); ++i) {  // ray r was cast in slice r / 400, at its end
    ASSERT_NEAR(scan->dt[i], (scan->ray[i] / 400 + 1) * 0.002, 1e-7) << i;  // dt is a float
  }
}

TEST(Lidar, SweepDistortsWhenMoving)
{
  Scene scene;
  mid360::Lidar sweep(params(scene, 0.0, mid360::ScanMode::Sweep), pattern());
  mid360::Lidar instant(params(scene), pattern());
  sweep.attach(scene.m, scene.d, 1);
  instant.attach(scene.m, scene.d, 1);
  for (int k = 1; k <= 50; ++k) {  // the sensor sinks at 1 m/s during the scan
    scene.move("sensor", 0.0, 0.0, -0.002);
    sweep.advance(scene.m, scene.d, k * 0.002);
    instant.advance(scene.m, scene.d, k * 0.002);
  }
  const auto a = sweep.take_scan(), b = instant.take_scan();
  ASSERT_TRUE(a && b);
  // the first slice (rays about 52 degrees up) was cast 0.098 m higher than the instant scan's pose: its roof points
  // are nearer by about 0.098 / sin(52 deg)
  std::map<int, double> instant_range;
  for (size_t i = 0; i < b->points.size(); ++i) instant_range[b->ray[i]] = b->points[i].norm();
  const int roof = scene.geom("roof");
  int compared = 0;
  for (size_t i = 0; i < a->points.size(); ++i) {
    if (a->ray[i] >= 400 || a->geom[i] != roof || !instant_range.count(a->ray[i])) continue;
    EXPECT_LT(a->points[i].norm(), instant_range[a->ray[i]] - 0.05);
    ++compared;
  }
  EXPECT_GT(compared, 0);
}

TEST(Lidar, RangeRuleAppliesBeforeAndAfterNoise)
{
  const Scene housed(kHoused, true);
  auto near = params(housed, 0.02);
  near.min_range_m = 0.07;  // inside the housing's 0.05 to 0.087 m
  const auto [below_before, below_after] = check_range_rule(housed, near);
  EXPECT_GT(below_before, 0);
  EXPECT_GT(below_after, 0);
  const Scene scene;
  auto far = params(scene, 0.02);
  far.max_range_m = 5.0;
  const auto [beyond_before, beyond_after] = check_range_rule(scene, far);
  EXPECT_GT(beyond_before, 0);
  EXPECT_GT(beyond_after, 0);
}

TEST(Lidar, RayFromInsideGeomSeesTheExitFace)
{
  // a 0.3 m cube around the sensor
  const Scene scene(R"(<mujoco><worldbody><geom name="ground" type="plane" size="0 0 0.05"/>
    <geom name="cage" type="box" pos="0 0 1.2" size="0.15 0.15 0.15"/>
    <body name="sensor" mocap="true" pos="0 0 1.2"><site name="lidar"/></body></worldbody></mujoco>)",
                    true);
  mid360::Lidar lidar(params(scene), pattern());
  lidar.attach(scene.m, scene.d, 1);
  const auto scan = one_scan(lidar, scene);
  int on_cage = 0;
  for (size_t i = 0; i < scan.points.size(); ++i) {
    ASSERT_GT(scan.points[i].norm(), 0.1);
    on_cage += scan.geom[i] == scene.geom("cage");
    if (scan.geom[i] == scene.geom("cage")) ASSERT_LE(scan.points[i].norm(), 0.15 * std::sqrt(3.0) + 1e-6);
  }
  EXPECT_GT(on_cage, 0);
}

TEST(Lidar, NoiseIsThePerRayDraw)
{
  const Scene scene;
  mid360::Lidar clean(params(scene, 0.0), pattern()), noisy(params(scene, 0.02), pattern());
  clean.attach(scene.m, scene.d, 77);
  noisy.attach(scene.m, scene.d, 77);
  const auto a = one_scan(clean, scene), b = one_scan(noisy, scene);
  std::map<int, double> range;
  for (size_t i = 0; i < a.points.size(); ++i) range[a.ray[i]] = a.points[i].cast<double>().norm();
  int compared = 0;
  for (size_t i = 0; i < b.points.size(); ++i) {
    if (!range.count(b.ray[i])) continue;
    const double residual = b.points[i].cast<double>().norm() - range[b.ray[i]];
    ASSERT_NEAR(residual, mid360::range_noise(77u, 0u, b.ray[i], 0.02f), 2e-5) << i;  // float points
    ++compared;
  }
  EXPECT_GT(compared, 10000);
}

TEST(Lidar, WindowWrapsAroundThePattern)
{
  // 7 directions, 3 per scan: scan 2 takes directions 6, 0 and 1
  mid360::ScanPattern seven;
  for (int i = 0; i < 7; ++i) seven.directions.push_back(Eigen::Vector3d(std::cos(0.9 * i), std::sin(0.9 * i), 0.2).normalized());
  const Scene scene;
  auto p = params(scene);
  p.points_per_scan = 3;
  mid360::Lidar lidar(p, seven);
  lidar.attach(scene.m, scene.d, 1);
  for (int s = 0; s < 5; ++s) {
    const auto scan = one_scan(lidar, scene, 0.1 * s);
    ASSERT_EQ(scan.points.size(), 3u) << "scan " << s;
    for (int i = 0; i < 3; ++i) {
      const Eigen::Vector3d expected = seven.directions[(3 * s + scan.ray[i]) % 7];
      EXPECT_NEAR(scan.points[i].cast<double>().normalized().dot(expected), 1.0, 1e-6) << "scan " << s << " point " << i;
    }
  }
}

TEST(Lidar, SmallScansKeepTheRate)
{
  // with few points per scan, rounding must not complete a sweep scan before its period
  const Scene scene;
  for (const int points : {1, 4, 25}) {
    auto p = params(scene, 0.0, mid360::ScanMode::Sweep);
    p.points_per_scan = points;
    mid360::Lidar lidar(p, pattern());
    lidar.attach(scene.m, scene.d, 1);
    for (int k = 1; k <= 500; ++k) lidar.advance(scene.m, scene.d, k * 0.002);  // 1 s
    std::vector<double> ends;
    while (auto scan = lidar.take_scan()) ends.push_back(scan->t_end);
    ASSERT_EQ(ends.size(), 10u) << points << " points per scan";
    EXPECT_NEAR(ends[0], 0.1, 1e-9) << points << " points per scan";
  }
}

TEST(Lidar, LateTimesKeepTheRate)
{
  // time accumulated step by step far from zero (days of simulated time) rounds by more than 1e-9 per scan
  const Scene scene;
  for (const auto mode : {mid360::ScanMode::Sweep, mid360::ScanMode::Instant}) {
    auto p = params(scene, 0.0, mode);
    p.points_per_scan = 100;
    mid360::Lidar lidar(p, pattern());
    double t = 300000.0;
    lidar.attach(scene.m, scene.d, 1, t);
    for (int k = 1; k <= 500; ++k) lidar.advance(scene.m, scene.d, t += 0.002);
    int scans = 0;
    while (auto scan = lidar.take_scan()) {
      EXPECT_NEAR(scan->t_end - scan->t_start, 0.1, 1e-6) << "scan " << scan->scan;
      ++scans;
    }
    EXPECT_EQ(scans, 10);
  }
}

TEST(Lidar, NoScanIsLostBetweenReads)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene, 0.0, mid360::ScanMode::Sweep), pattern());
  lidar.attach(scene.m, scene.d, 3);
  for (int k = 1; k <= 250; ++k) lidar.advance(scene.m, scene.d, k * 0.002);  // five scans, no reads
  std::vector<uint32_t> seen;
  while (auto s = lidar.take_scan()) seen.push_back(s->scan);
  EXPECT_EQ(seen, (std::vector<uint32_t>{0, 1, 2, 3, 4}));
}

TEST(Lidar, DropoutRemovesItsShare)
{
  const Scene scene;
  auto with = params(scene);
  mid360::Lidar full(with, pattern());
  with.dropout = 0.25;
  mid360::Lidar dropped(with, pattern());
  full.attach(scene.m, scene.d, 1);
  dropped.attach(scene.m, scene.d, 1);
  const double kept = one_scan(dropped, scene).points.size() / static_cast<double>(one_scan(full, scene).points.size());
  EXPECT_NEAR(kept, 0.75, 0.02);
}

TEST(Lidar, ScansCarryTheirCastTime)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene), pattern());
  lidar.attach(scene.m, scene.d, 1);
  const auto scan = one_scan(lidar, scene);
  EXPECT_GT(scan.cast_s, 0.0);
  EXPECT_LT(scan.cast_s, 1.0);
}

TEST(Lidar, TreeHitsATiltedBoxLikeMujoco)
{
  const Scene scene;
  const mid360::StaticBvh tree(scene.m, scene.d);
  const int tilted = scene.geom("tilted");
  int on_tilted = 0;
  for (double x = -2.6; x <= -1.4; x += 0.1) {
    for (double y = -2.6; y <= -1.4; y += 0.1) {
      const mjtNum from[3] = {x, y, 3.0}, down[3] = {0.0, 0.0, -1.0};
      int g_mj = -1, g_tree = -1;
      const double t_mj = mj_ray(scene.m, scene.d, from, down, nullptr, 1, -1, &g_mj, nullptr);
      const double t_tree = tree.ray(Eigen::Vector3d(x, y, 3.0), Eigen::Vector3d(0.0, 0.0, -1.0), g_tree);
      ASSERT_EQ(g_tree, g_mj);
      ASSERT_EQ(t_tree, t_mj);
      on_tilted += g_mj == tilted;
    }
  }
  EXPECT_GT(on_tilted, 20);
}

TEST(Lidar, LabelsAreGeomIds)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene), pattern());
  lidar.attach(scene.m, scene.d, 1);
  const auto scan = one_scan(lidar, scene);
  const mjtNum * origin = scene.d->site_xpos + 3 * scene.site();
  for (size_t i = 0; i < scan.points.size(); ++i) {
    const Eigen::Vector3d dir = pattern().directions[scan.ray[i]];
    const mjtNum vec[3] = {dir.x(), dir.y(), dir.z()};
    int geom = -1;
    mj_ray(scene.m, scene.d, origin, vec, nullptr, 1, -1, &geom, nullptr);
    ASSERT_EQ(scan.geom[i], geom) << i;
  }
}

TEST(Lidar, FallsBackForOtherStaticGeoms)
{
  const Scene scene(MID360_TEST_DATA "/scene_mixed.xml");
  mid360::Lidar automatic(params(scene), pattern());
  automatic.attach(scene.m, scene.d, 1);
  EXPECT_FALSE(automatic.uses_tree());
  auto off = params(scene);
  off.tree = mid360::TreeUse::Off;
  mid360::Lidar without(off, pattern());
  without.attach(scene.m, scene.d, 1);
  const auto a = one_scan(automatic, scene), b = one_scan(without, scene);
  ASSERT_EQ(a.points.size(), b.points.size());
  for (size_t i = 0; i < a.points.size(); ++i) ASSERT_EQ(a.geom[i], b.geom[i]);
  int on_ball = 0;
  for (const int g : a.geom) on_ball += g == scene.geom("ball");
  EXPECT_GT(on_ball, 0);
  auto on = params(scene);
  on.tree = mid360::TreeUse::On;
  mid360::Lidar forced(on, pattern());
  const auto what = what_of([&] { forced.attach(scene.m, scene.d, 1); });
  EXPECT_NE(what.find("ball"), std::string::npos) << what;
}

TEST(Lidar, UnevenTimestepCastsEveryRayOnce)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene, 0.0, mid360::ScanMode::Sweep), pattern());
  lidar.attach(scene.m, scene.d, 1);
  for (int k = 1; k <= 200; ++k) lidar.advance(scene.m, scene.d, k * 0.003);  // 0.003 s does not divide 0.1 s
  int scans = 0;
  while (auto scan = lidar.take_scan()) {
    EXPECT_EQ(scan->rays, 20000);
    int next = 0;  // the batches partition the rays 0 .. N - 1 in order
    for (const auto & batch : scan->batches) {
      EXPECT_EQ(batch.first_ray, next);
      next += batch.rays;
    }
    EXPECT_EQ(next, 20000);
    ++scans;
  }
  EXPECT_GE(scans, 5);
}

TEST(Lidar, ExcludesTheSensorBody)
{
  // the sensor sits inside a housing box on its own body: excluded, the rays pass through it
  const Scene scene(kHoused, true);
  auto near = params(scene);
  near.min_range_m = 0.01;  // the housing's faces lie within 0.1 m of the site
  mid360::Lidar seeing(near, pattern());
  near.exclude_body = mj_name2id(scene.m, mjOBJ_BODY, "sensor");
  mid360::Lidar excluding(near, pattern());
  seeing.attach(scene.m, scene.d, 1);
  excluding.attach(scene.m, scene.d, 1);
  int seen = 0, excluded = 0, wall = 0;
  for (const int g : one_scan(seeing, scene).geom) seen += g == scene.geom("housing");
  for (const int g : one_scan(excluding, scene).geom) {
    excluded += g == scene.geom("housing");
    wall += g == scene.geom("wall");
  }
  EXPECT_GT(seen, 0);
  EXPECT_EQ(excluded, 0);
  EXPECT_GT(wall, 0);
}

TEST(Lidar, RejectsBadParameters)
{
  const Scene scene;
  const auto bad = [&](const std::function<void(mid360::LidarParams &)> & change, const std::string & name) {
    auto p = params(scene);
    change(p);
    std::string what;
    try {
      mid360::Lidar lidar(p, pattern());
      lidar.attach(scene.m, scene.d, 1);
    } catch (const std::invalid_argument & error) {
      what = error.what();
    }
    EXPECT_NE(what.find(name), std::string::npos) << name << ": " << what;
  };
  const double inf = std::numeric_limits<double>::infinity(), nan = std::numeric_limits<double>::quiet_NaN();
  bad([](auto & p) { p.rate_hz = 0.0; }, "rate");
  bad([&](auto & p) { p.rate_hz = inf; }, "rate");
  bad([&](auto & p) { p.rate_hz = nan; }, "rate");
  bad([](auto & p) { p.points_per_scan = 0; }, "points_per_scan");
  bad([](auto & p) { p.points_per_scan = 800001; }, "points_per_scan");
  bad([](auto & p) { p.min_range_m = 80.0; }, "range");
  bad([](auto & p) { p.min_range_m = -1.0; }, "range");
  bad([&](auto & p) { p.max_range_m = inf; }, "range");
  bad([&](auto & p) { p.min_range_m = nan; }, "range");
  bad([](auto & p) { p.dropout = 1.0; }, "dropout");
  bad([](auto & p) { p.dropout = -0.1; }, "dropout");
  bad([&](auto & p) { p.dropout = nan; }, "dropout");
  bad([](auto & p) { p.sigma_m = -0.1; }, "sigma");
  bad([&](auto & p) { p.sigma_m = inf; }, "sigma");
  bad([&](auto & p) { p.sigma_m = nan; }, "sigma");
  bad([](auto & p) { p.site = 99; }, "site");
  bad([](auto & p) { p.exclude_body = 99; }, "exclude_body");
  bad([](auto & p) { p.exclude_body = 0; }, "world");
}

TEST(Lidar, TreeFollowsItsSetting)
{
  const Scene scene;
  for (const auto & [use, expected] : std::vector<std::pair<mid360::TreeUse, bool>>{
         {mid360::TreeUse::Auto, true}, {mid360::TreeUse::On, true}, {mid360::TreeUse::Off, false}}) {
    auto p = params(scene);
    p.tree = use;
    mid360::Lidar lidar(p, pattern());
    lidar.attach(scene.m, scene.d, 1);
    EXPECT_EQ(lidar.uses_tree(), expected) << static_cast<int>(use);
  }
}

TEST(Lidar, TreeSkipsAnExcludedStaticBody)
{
  // the sensor on a fixed mast (a body without joints: static) inside a cylinder housing; the mast is excluded, so the
  // tree takes the other static geoms and leaves the housing out, as MuJoCo's casting does
  const Scene scene(R"(<mujoco><worldbody><geom name="ground" type="plane" size="0 0 0.05"/>
    <geom name="wall" type="box" pos="3 0 1" size="0.1 5 1"/>
    <body name="mast" pos="0 0 1.2"><site name="lidar"/>
      <geom name="housing" type="cylinder" size="0.05 0.05"/></body></worldbody></mujoco>)",
                    true);
  auto p = params(scene);
  p.exclude_body = mj_name2id(scene.m, mjOBJ_BODY, "mast");
  auto off = p;
  off.tree = mid360::TreeUse::Off;
  mid360::Lidar reference(off, pattern());
  reference.attach(scene.m, scene.d, 1);
  const auto expected = one_scan(reference, scene);
  int wall = 0;
  for (const int g : expected.geom) wall += g == scene.geom("wall");
  EXPECT_GT(wall, 0);
  for (const auto use : {mid360::TreeUse::Auto, mid360::TreeUse::On}) {
    p.tree = use;
    mid360::Lidar lidar(p, pattern());
    lidar.attach(scene.m, scene.d, 1);
    EXPECT_TRUE(lidar.uses_tree()) << static_cast<int>(use);
    const auto scan = one_scan(lidar, scene);
    ASSERT_EQ(scan.points.size(), expected.points.size());
    for (size_t i = 0; i < scan.points.size(); ++i) {
      ASSERT_EQ(scan.geom[i], expected.geom[i]) << i;
      ASSERT_LE((scan.points[i] - expected.points[i]).norm(), 1e-6f) << i;
    }
  }
}

TEST(Lidar, BatchPosesPutPointsOnTheSurfacesTheyHit)
{
  // the sensor, tilted, turns about z and moves east while it sweeps: each point, placed by its batch's pose, lies on
  // the geom it names, at its range
  const Scene scene;
  const int sensor = mj_name2id(scene.m, mjOBJ_BODY, "sensor");
  auto p = params(scene, 0.0, mid360::ScanMode::Sweep);
  p.exclude_body = sensor;
  mid360::Lidar lidar(p, pattern());
  lidar.attach(scene.m, scene.d, 1);
  const int mocap = scene.m->body_mocapid[sensor];
  std::map<double, std::pair<Eigen::Vector3d, Eigen::Quaterniond>> pose;  // the site's pose at each step
  for (int k = 1; k <= 100; ++k) {
    const Eigen::Quaterniond q(Eigen::AngleAxisd(0.012 * k, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()));
    scene.d->mocap_quat[4 * mocap] = q.w();
    scene.d->mocap_quat[4 * mocap + 1] = q.x();
    scene.d->mocap_quat[4 * mocap + 2] = q.y();
    scene.d->mocap_quat[4 * mocap + 3] = q.z();
    scene.d->mocap_pos[3 * mocap] += 0.002;
    mj_fwdPosition(scene.m, scene.d);
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(scene.d->site_xmat + 9 * scene.site());
    pose[k * 0.002] = {Eigen::Vector3d(scene.d->site_xpos + 3 * scene.site()), Eigen::Quaterniond(Eigen::Matrix3d(R))};
    lidar.advance(scene.m, scene.d, k * 0.002);
  }
  int scans = 0, checked = 0;
  while (auto scan = lidar.take_scan()) {
    ++scans;
    int next = 0;
    for (const auto & b : scan->batches) {
      ASSERT_EQ(b.first_point, next);
      next += b.points;
      const auto & [position, rotation] = pose.at(b.t);
      EXPECT_LE((b.sensor_position - position).norm(), 1e-12);
      EXPECT_LE(b.sensor_rotation.angularDistance(rotation), 1e-9);
      for (int i = b.first_point; i < b.first_point + b.points; ++i) {
        EXPECT_FLOAT_EQ(scan->dt[i], static_cast<float>(b.t - scan->t_start));
        const Eigen::Vector3d local = pattern().directions[scan->scan * 20000 + scan->ray[i]];
        ASSERT_NEAR(scan->points[i].cast<double>().normalized().dot(local), 1.0, 1e-6) << "sensor frame, point " << i;
        const Eigen::Vector3d dir = b.sensor_rotation * local;
        int geom = -1;
        const double dist = mj_ray(scene.m, scene.d, position.data(), dir.data(), nullptr, 1, sensor, &geom, nullptr);
        ASSERT_EQ(geom, scan->geom[i]) << "scan " << scan->scan << " point " << i;
        ASSERT_NEAR(dist, scan->points[i].cast<double>().norm(), 1e-5) << "scan " << scan->scan << " point " << i;
        ++checked;
      }
    }
    EXPECT_EQ(next, static_cast<int>(scan->points.size()));
  }
  EXPECT_EQ(scans, 2);
  EXPECT_GT(checked, 30000);
}

TEST(Lidar, SweepNoiseAndDropoutsFollowTheRay)
{
  // in sweep mode a scan's rays come in slices; the noise and the dropout draw still go by the ray's index in its scan
  const Scene scene;
  auto noisy_params = params(scene, 0.02, mid360::ScanMode::Sweep);
  noisy_params.dropout = 0.3;
  mid360::Lidar clean(params(scene, 0.0, mid360::ScanMode::Sweep), pattern()), noisy(noisy_params, pattern());
  clean.attach(scene.m, scene.d, 11);
  noisy.attach(scene.m, scene.d, 11);
  for (int k = 1; k <= 100; ++k) {
    clean.advance(scene.m, scene.d, k * 0.002);
    noisy.advance(scene.m, scene.d, k * 0.002);
  }
  clean.take_scan();
  noisy.take_scan();
  const auto a = clean.take_scan(), b = noisy.take_scan();  // scan 1
  ASSERT_TRUE(a && b);
  ASSERT_EQ(b->scan, 1u);
  std::map<int, size_t> got;
  for (size_t i = 0; i < b->points.size(); ++i) got[b->ray[i]] = i;
  size_t kept = 0;
  for (size_t i = 0; i < a->points.size(); ++i) {
    const int ray = a->ray[i];
    const bool expected = mid360::uniform(11u, 1u, ray) >= 0.3;
    ASSERT_EQ(got.count(ray) == 1, expected) << "ray " << ray;
    if (!expected) continue;
    ++kept;
    const double residual = b->points[got[ray]].cast<double>().norm() - a->points[i].cast<double>().norm();
    ASSERT_NEAR(residual, mid360::range_noise(11u, 1u, ray, 0.02f), 2e-5) << "ray " << ray;
  }
  EXPECT_EQ(b->points.size(), kept);
  EXPECT_GT(kept, 10000u);
}

TEST(Lidar, AdvanceBeforeAttachThrows)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene), pattern());
  EXPECT_THROW(lidar.advance(scene.m, scene.d, 0.1), std::logic_error);
}

TEST(Lidar, FailedAttachKeepsTheRun)
{
  const Scene scene, mixed(MID360_TEST_DATA "/scene_mixed.xml");
  auto p = params(scene);
  p.tree = mid360::TreeUse::On;
  mid360::Lidar lidar(p, pattern());
  lidar.attach(scene.m, scene.d, 1);
  one_scan(lidar, scene);
  EXPECT_THROW(lidar.attach(mixed.m, mixed.d, 1), std::runtime_error);  // the ball: no tree
  EXPECT_TRUE(lidar.uses_tree());
  EXPECT_EQ(one_scan(lidar, scene, 0.1).scan, 1u);
}

TEST(Lidar, AttachRestartsTheRun)
{
  const Scene scene;
  mid360::Lidar lidar(params(scene, 0.02, mid360::ScanMode::Sweep), pattern());
  mid360::Lidar fresh(params(scene, 0.02, mid360::ScanMode::Sweep), pattern());
  lidar.attach(scene.m, scene.d, 9);
  for (int k = 1; k <= 125; ++k) lidar.advance(scene.m, scene.d, k * 0.002);  // two scans queued, a third half cast
  lidar.attach(scene.m, scene.d, 9, 5.0);
  EXPECT_FALSE(lidar.take_scan());
  lidar.advance(scene.m, scene.d, 5.1);
  fresh.attach(scene.m, scene.d, 9);
  fresh.advance(scene.m, scene.d, 0.1);
  const auto a = lidar.take_scan(), b = fresh.take_scan();
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->scan, 0u);
  EXPECT_DOUBLE_EQ(a->t_start, 5.0);
  EXPECT_EQ(a->rays, 20000);
  ASSERT_EQ(a->points.size(), b->points.size());
  for (size_t i = 0; i < a->points.size(); ++i) {
    ASSERT_EQ(a->ray[i], b->ray[i]);
    ASSERT_EQ(a->geom[i], b->geom[i]);
    ASSERT_EQ(a->points[i], b->points[i]);
  }
}
