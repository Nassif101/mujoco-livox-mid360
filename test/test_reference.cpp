// Equivalence with the implementation this library was ported from: test/data/reference_scans.json holds scans that
// implementation cast on test/data/scene.xml (seed 7, 2000 points per scan, the sensor moving east at 0.5 m/s, two
// sweep and two instant scans). The same setup here must give the same rays, geoms and points.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

namespace
{
std::vector<mid360::Scan> replay(mid360::ScanMode mode)
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(MID360_TEST_DATA "/scene.xml", nullptr, error, sizeof error);
  if (!m) throw std::runtime_error(error);
  mjData * d = mj_makeData(m);
  mj_forward(m, d);
  mid360::LidarParams p;
  p.site = mj_name2id(m, mjOBJ_SITE, "lidar");
  p.points_per_scan = 2000;
  p.sigma_m = 0.02;
  p.mode = mode;
  mid360::Lidar lidar(p, mid360::load_pattern(MID360_PATTERN_BIN));
  lidar.attach(m, d, 7);
  const int sensor = m->body_mocapid[mj_name2id(m, mjOBJ_BODY, "sensor")];
  for (int k = 1; k <= 100; ++k) {
    d->mocap_pos[3 * sensor] += 0.001;
    mj_fwdPosition(m, d);
    lidar.advance(m, d, k * 0.002, 0.002);
  }
  std::vector<mid360::Scan> scans;
  while (auto scan = lidar.take_scan()) scans.push_back(*scan);
  mj_deleteData(d);
  mj_deleteModel(m);
  return scans;
}

void expect_equal(const nlohmann::json & reference, const std::vector<mid360::Scan> & scans)
{
  ASSERT_EQ(scans.size(), reference.size());
  for (size_t s = 0; s < scans.size(); ++s) {
    const auto & r = reference[s];
    EXPECT_EQ(scans[s].scan, r.at("scan").get<uint32_t>());
    EXPECT_DOUBLE_EQ(scans[s].t_start, r.at("t_start").get<double>());
    EXPECT_EQ(scans[s].rays, r.at("rays").get<int>());
    const auto & points = r.at("points");
    ASSERT_EQ(scans[s].points.size(), points.size()) << "scan " << s;
    for (size_t i = 0; i < points.size(); ++i) {
      ASSERT_EQ(scans[s].ray[i], points[i][0].get<int>()) << "scan " << s << " point " << i;
      ASSERT_EQ(scans[s].geom[i], points[i][1].get<int>()) << "scan " << s << " point " << i;
      const Eigen::Vector3f expected(points[i][2].get<float>(), points[i][3].get<float>(), points[i][4].get<float>());
      ASSERT_LE((scans[s].points[i] - expected).norm(), 1e-6f) << "scan " << s << " point " << i;
    }
  }
}
}  // namespace

TEST(Reference, ScansMatchTheReference)
{
  std::ifstream in(MID360_TEST_DATA "/reference_scans.json");
  const auto reference = nlohmann::json::parse(in);
  expect_equal(reference.at("sweep"), replay(mid360::ScanMode::Sweep));
  expect_equal(reference.at("instant"), replay(mid360::ScanMode::Instant));
}
