// The static-geometry tree against MuJoCo's own ray casts on small models: exact ties, invisible geoms, finite planes,
// rays along a face plane, the unsupported-geom error, which models the tree takes.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <random>
#include <stdexcept>
#include <string>

#include "mid360/static_bvh.hpp"



namespace
{
struct Xml
{
  mjModel * m = nullptr;
  mjData * d = nullptr;
  explicit Xml(const std::string & body)
  {
    const std::string xml = "<mujoco><worldbody>" + body + "</worldbody></mujoco>";
    mjSpec * spec = mj_parseXMLString(xml.c_str(), nullptr, nullptr, 0);
    m = mj_compile(spec, nullptr);
    mj_deleteSpec(spec);
    d = mj_makeData(m);
    mj_kinematics(m, d);
  }
  ~Xml()
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  // MuJoCo's answer among every geom
  double mujoco(const Eigen::Vector3d & o, const Eigen::Vector3d & v, int & geom) const
  {
    const mjtNum p[3] = {o.x(), o.y(), o.z()}, vec[3] = {v.x(), v.y(), v.z()};
    return mj_ray(m, d, p, vec, nullptr, 1, -1, &geom, nullptr);
  }
};
}  // namespace

TEST(StaticBvh, ExactTieGoesToTheLowestGeomLikeMujoco)
{
  // two boxes whose front faces (x = 1) are coplanar and overlap for 0 < y < 1: a ray there hits both at the same t
  for (const std::string order : {"ab", "ba"}) {
    const std::string a = R"(<geom name="a" type="box" pos="2 -0.5 1" size="1 1 1"/>)";
    const std::string b = R"(<geom name="b" type="box" pos="2 1 1" size="1 1 1"/>)";
    const Xml x(order == "ab" ? a + b : b + a);
    const mid360::StaticBvh bvh(x.m, x.d);
    int g_bvh = -1, g_mj = -1;
    const Eigen::Vector3d o(0.0, 0.5, 1.0), v(1.0, 0.0, 0.0);
    EXPECT_DOUBLE_EQ(bvh.ray(o, v, g_bvh), x.mujoco(o, v, g_mj)) << order;
    EXPECT_EQ(g_bvh, g_mj) << order;
    EXPECT_EQ(g_bvh, 0) << order;  // the lower geom id
  }
}

TEST(StaticBvh, MatchesMujocoOnRandomRays)
{
  std::string body = R"(<geom name="floor" type="plane" size="0 0 0.05"/><geom name="pad" type="plane" pos="0 0 0.5" size="1 1 0.05"/>)";
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> u(-5.0, 5.0), s(0.1, 1.5), yaw(-3.2, 3.2);
  for (int i = 0; i < 60; ++i)
    body += "<geom type=\"box\" pos=\"" + std::to_string(u(rng)) + " " + std::to_string(u(rng)) + " " + std::to_string(s(rng)) +
            "\" size=\"" + std::to_string(s(rng)) + " " + std::to_string(s(rng)) + " " + std::to_string(s(rng)) +
            "\" euler=\"" + std::to_string(0.3 * yaw(rng) / 3.2) + " " + std::to_string(0.3 * yaw(rng) / 3.2) + " " +
            std::to_string(yaw(rng)) + "\"/>";  // mostly yaw, some roll and pitch
  body += R"(<geom name="ghost" type="box" pos="0 0 3" size="10 10 0.1" rgba="1 1 1 0"/>)";  // invisible: skipped by both
  const Xml x(body);
  const mid360::StaticBvh bvh(x.m, x.d);
  std::normal_distribution<double> n(0.0, 1.0);
  int hits = 0;
  for (int k = 0; k < 20000; ++k) {
    const Eigen::Vector3d o(u(rng), u(rng), 0.3 + 2.0 * std::abs(n(rng)));
    Eigen::Vector3d v(n(rng), n(rng), n(rng));
    if (k % 50 == 0) v.z() = 0.0;  // rays along horizontal face planes
    v.normalize();
    int g_bvh = -1, g_mj = -1;
    const double t_bvh = bvh.ray(o, v, g_bvh), t_mj = x.mujoco(o, v, g_mj);
    ASSERT_EQ(g_bvh, g_mj) << k;
    if (g_mj >= 0) {
      ASSERT_NEAR(t_bvh, t_mj, 1e-12) << k;
      ++hits;
    }
  }
  EXPECT_GT(hits, 10000);
}

TEST(StaticBvh, UnsupportedStaticGeomNamesTheWayOut)
{
  const Xml x(R"(<geom name="pipe" type="cylinder" size="0.1 1"/>)");
  try {
    mid360::StaticBvh bvh(x.m, x.d);
    FAIL() << "no error";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("pipe"), std::string::npos);
    EXPECT_NE(std::string(e.what()).find("tree"), std::string::npos);
  }
}

TEST(StaticBvh, SupportsOnlyBoxesAndPlanes)
{
  char error[1000] = "";
  mjModel * plain = mj_loadXML(MID360_TEST_DATA "/scene.xml", nullptr, error, sizeof error);
  ASSERT_NE(plain, nullptr) << error;
  mjModel * mixed = mj_loadXML(MID360_TEST_DATA "/scene_mixed.xml", nullptr, error, sizeof error);
  ASSERT_NE(mixed, nullptr) << error;
  EXPECT_TRUE(mid360::StaticBvh::supports(plain));
  EXPECT_FALSE(mid360::StaticBvh::supports(mixed));
  // the tree on the plain scene holds its static boxes and the plane, not the mocap bodies' geoms
  mjData * d = mj_makeData(plain);
  mj_kinematics(plain, d);
  EXPECT_EQ(mid360::StaticBvh(plain, d).geoms(), 8);
  mj_deleteData(d);
  mj_deleteModel(mixed);
  mj_deleteModel(plain);
}

TEST(StaticBvh, TieBetweenABoxAndAPlaneGoesToTheLowerGeom)
{
  // the box's top face is flush with the plane declared after it: both hits at t = 1; mj_ray returns the box (id 0)
  const Xml x(R"(<geom name="block" type="box" pos="0 0 -1" size="1 1 1"/><geom name="floor" type="plane" size="0 0 0.05"/>)");
  const mid360::StaticBvh bvh(x.m, x.d);
  int g_bvh = -1, g_mj = -1;
  const Eigen::Vector3d o(0.3, 0.2, 1.0), v(0.0, 0.0, -1.0);
  EXPECT_EQ(bvh.ray(o, v, g_bvh), x.mujoco(o, v, g_mj));
  EXPECT_EQ(g_mj, 0);
  EXPECT_EQ(g_bvh, g_mj);
}

TEST(StaticBvh, TieAcrossLeavesGoesToTheLowerGeom)
{
  // boxes 0 and 11 have coplanar front faces (x = 5) and overlap in y; ten boxes between them spread the tree
  std::string body = R"(<geom name="first" type="box" pos="6 0 1" size="1 1 1"/>)";
  for (int i = 0; i < 10; ++i) body += "<geom type=\"box\" pos=\"" + std::to_string(-20 + 4 * i) + " 8 1\" size=\"1 1 1\"/>";
  body += R"(<geom name="last" type="box" pos="6 1.5 1" size="1 1 1"/>)";
  const Xml x(body);
  const mid360::StaticBvh bvh(x.m, x.d);
  int g_bvh = -1, g_mj = -1;
  const Eigen::Vector3d o(0.0, 0.75, 1.0), v(1.0, 0.0, 0.0);
  EXPECT_EQ(bvh.ray(o, v, g_bvh), x.mujoco(o, v, g_mj));
  EXPECT_EQ(g_mj, 0);
  EXPECT_EQ(g_bvh, g_mj);
}

TEST(StaticBvh, JointlessChildBodiesAreStatic)
{
  // a shelf on a jointless child body is static (welded to the world); a box on a free body is not
  const Xml x(R"(<geom name="floor" type="plane" size="0 0 0.05"/>
    <body name="rack" pos="3 0 0"><body name="shelf" pos="0 0 1"><geom name="board" type="box" size="1 0.5 0.05"/></body></body>
    <body name="crate" pos="-3 0 1"><freejoint/><geom name="crate" type="box" size="0.3 0.3 0.3"/></body>)");
  const mid360::StaticBvh bvh(x.m, x.d);
  EXPECT_EQ(bvh.geoms(), 2);  // the floor and the board
  int g_bvh = -1, g_mj = -1;
  const Eigen::Vector3d o(3.0, 0.0, 3.0), v(0.0, 0.0, -1.0);
  EXPECT_EQ(bvh.ray(o, v, g_bvh), x.mujoco(o, v, g_mj));
  EXPECT_EQ(g_bvh, mj_name2id(x.m, mjOBJ_GEOM, "board"));
  const Xml nested_sphere(R"(<body name="rack"><geom name="knob" type="sphere" size="0.1"/></body>)");
  EXPECT_FALSE(mid360::StaticBvh::supports(nested_sphere.m));
}

TEST(StaticBvh, InvisibleThroughItsMaterialIsSkipped)
{
  // invisible through the material's alpha, not the geom's
  const std::string xml = R"(<mujoco><asset><material name="clear" rgba="1 1 1 0"/></asset><worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/><geom name="glass" type="box" pos="0 0 1" size="1 1 0.05" material="clear"/>
    <geom name="ball" type="sphere" pos="5 5 1" size="0.1" material="clear"/></worldbody></mujoco>)";
  mjSpec * spec = mj_parseXMLString(xml.c_str(), nullptr, nullptr, 0);
  mjModel * m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  mjData * d = mj_makeData(m);
  mj_kinematics(m, d);
  const mid360::StaticBvh bvh(m, d);
  EXPECT_EQ(bvh.geoms(), 1);                       // the floor only
  EXPECT_TRUE(mid360::StaticBvh::supports(m));     // the invisible sphere does not count
  int geom = -1;
  bvh.ray(Eigen::Vector3d(0, 0, 3), Eigen::Vector3d(0, 0, -1), geom);
  EXPECT_EQ(geom, mj_name2id(m, mjOBJ_GEOM, "floor"));
  mj_deleteData(d);
  mj_deleteModel(m);
}
