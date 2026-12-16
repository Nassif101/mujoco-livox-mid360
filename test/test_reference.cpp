// Equivalence with the implementation this library was ported from: test/data/reference_scans.json holds scans that
// implementation cast on test/data/scene.xml with the full Mid-360 pattern (the build's mid360.bin). The setup:
// 3000 points per scan at 10 Hz, range (0.1, 70) m, sigma 0.02 m, dropout 0.1, seed 4294967303 (above 2^32, so the
// seed fold matters), the sensor turned by Rz(100 deg) Rx(120 deg) and moving east at 0.5 m/s and down at 0.25 m/s,
// 100 steps of 2 ms: two sweep scans and two instant scans. The same setup here must give the same scans: rays, geoms,
// points, time offsets and cast batches.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Replay
{
  std::vector<mid360::Scan> scans;
  std::map<std::string, int> hits;  // geom name -> points over all scans
  bool used_tree = false;
};

Replay replay(mid360::ScanMode mode)
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(MID360_TEST_DATA "/scene.xml", nullptr, error, sizeof error);
  if (!m) throw std::runtime_error(error);
  mjData * d = mj_makeData(m);
  mid360::LidarParams p;
  p.site = mj_name2id(m, mjOBJ_SITE, "lidar");
  p.rate_hz = 10.0;
  p.points_per_scan = 3000;
  p.min_range_m = 0.1;
  p.max_range_m = 70.0;
  p.sigma_m = 0.02;
  p.dropout = 0.1;
  p.mode = mode;
  p.tree = mid360::TreeUse::Auto;
  p.exclude_body = -1;
  mid360::Lidar lidar(p, mid360::load_pattern(MID360_PATTERN_BIN));
  const int sensor = m->body_mocapid[mj_name2id(m, mjOBJ_BODY, "sensor")];
  const Eigen::Quaterniond q = Eigen::AngleAxisd(100.0 * kPi / 180.0, Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(120.0 * kPi / 180.0, Eigen::Vector3d::UnitX());
  d->mocap_quat[4 * sensor] = q.w();
  d->mocap_quat[4 * sensor + 1] = q.x();
  d->mocap_quat[4 * sensor + 2] = q.y();
  d->mocap_quat[4 * sensor + 3] = q.z();
  mj_forward(m, d);
  lidar.attach(m, d, 4294967303ull);
  Replay out;
  out.used_tree = lidar.uses_tree();
  for (int k = 1; k <= 100; ++k) {
    d->mocap_pos[3 * sensor] += 0.001;
    d->mocap_pos[3 * sensor + 2] -= 0.0005;
    mj_fwdPosition(m, d);
    lidar.advance(m, d, k * 0.002, 0.002);
  }
  while (auto scan = lidar.take_scan()) {
    for (const int g : scan->geom) out.hits[mj_id2name(m, mjOBJ_GEOM, g) ? mj_id2name(m, mjOBJ_GEOM, g) : "?"]++;
    out.scans.push_back(*scan);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  return out;
}

void expect_equal(const nlohmann::json & reference, const std::vector<mid360::Scan> & scans)
{
  ASSERT_EQ(scans.size(), reference.size());
  for (size_t s = 0; s < scans.size(); ++s) {
    const auto & r = reference[s];
    const auto & scan = scans[s];
    EXPECT_EQ(scan.scan, r.at("scan").get<uint32_t>());
    EXPECT_DOUBLE_EQ(scan.t_start, r.at("t_start").get<double>());
    EXPECT_DOUBLE_EQ(scan.t_end, r.at("t_end").get<double>());
    EXPECT_EQ(scan.rays, r.at("rays").get<int>());
    const auto & batches = r.at("batches");
    ASSERT_EQ(scan.batches.size(), batches.size()) << "scan " << s;
    for (size_t b = 0; b < batches.size(); ++b) {
      const auto & e = batches[b];
      const auto & got = scan.batches[b];
      ASSERT_DOUBLE_EQ(got.t, e[0].get<double>()) << "scan " << s << " batch " << b;
      ASSERT_EQ(got.first_point, e[1].get<int>()) << "scan " << s << " batch " << b;
      ASSERT_EQ(got.points, e[2].get<int>()) << "scan " << s << " batch " << b;
      ASSERT_EQ(got.first_ray, e[3].get<int>()) << "scan " << s << " batch " << b;
      ASSERT_EQ(got.rays, e[4].get<int>()) << "scan " << s << " batch " << b;
      const Eigen::Vector3d position(e[5].get<double>(), e[6].get<double>(), e[7].get<double>());
      ASSERT_LE((got.sensor_position - position).norm(), 1e-12) << "scan " << s << " batch " << b;
      const Eigen::Quaterniond rotation(e[8].get<double>(), e[9].get<double>(), e[10].get<double>(), e[11].get<double>());
      ASSERT_LE(got.sensor_rotation.angularDistance(rotation), 1e-9) << "scan " << s << " batch " << b;
    }
    const auto & points = r.at("points");
    ASSERT_EQ(scan.points.size(), points.size()) << "scan " << s;
    for (size_t i = 0; i < points.size(); ++i) {
      const auto & e = points[i];
      ASSERT_EQ(scan.ray[i], e[0].get<int>()) << "scan " << s << " point " << i;
      ASSERT_EQ(scan.geom[i], e[1].get<int>()) << "scan " << s << " point " << i;
      const Eigen::Vector3f expected(e[2].get<float>(), e[3].get<float>(), e[4].get<float>());
      ASSERT_LE((scan.points[i] - expected).norm(), 1e-6f) << "scan " << s << " point " << i;
      ASSERT_FLOAT_EQ(scan.dt[i], e[5].get<float>()) << "scan " << s << " point " << i;
    }
  }
}

nlohmann::json load_reference()
{
  std::ifstream in(MID360_TEST_DATA "/reference_scans.json");
  if (!in) throw std::runtime_error("cannot open " MID360_TEST_DATA "/reference_scans.json");
  return nlohmann::json::parse(in);
}
}  // namespace

TEST(Reference, ScansMatchTheReference)
{
  const auto reference = load_reference();
  const Replay sweep = replay(mid360::ScanMode::Sweep);
  const Replay instant = replay(mid360::ScanMode::Instant);
  // the fixture covers what the comparison needs: the tree path (static boxes and the plane) and MuJoCo's own casting
  // (the mocap mover), several surfaces, and a sweep that differs from an instant scan (the sensor moves)
  EXPECT_TRUE(sweep.used_tree);
  for (const auto * replayed : {&sweep, &instant}) {
    EXPECT_GT(replayed->hits.count("ground"), 0u);
    EXPECT_GT(replayed->hits.count("mover"), 0u);
    int walls = 0;
    for (const auto & [name, count] : replayed->hits) walls += name.rfind("wall_", 0) == 0 ? 1 : 0;
    EXPECT_GE(walls, 2);
  }
  ASSERT_EQ(sweep.scans.size(), 2u);
  ASSERT_EQ(instant.scans.size(), 2u);
  const auto & a = sweep.scans[1].points;
  const auto & b = instant.scans[1].points;
  EXPECT_FALSE(a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin())) << "sweep equals instant";
  expect_equal(reference.at("sweep"), sweep.scans);
  expect_equal(reference.at("instant"), instant.scans);
}
