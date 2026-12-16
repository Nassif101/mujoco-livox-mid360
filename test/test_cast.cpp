// The shared ray cast: with the static tree it returns the geoms MuJoCo's own ray casting returns among every geom, at
// the same distances to 1e-9 m (the batched and per-ray paths have been seen to differ in the last bits).
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "mid360/cast.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace
{
struct Model
{
  mjModel * m = nullptr;
  mjData * d = nullptr;
  explicit Model(const std::string & xml)
  {
    char error[1000] = "";
    mjSpec * spec = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof error);
    m = spec ? mj_compile(spec, nullptr) : nullptr;
    mj_deleteSpec(spec);
    if (!m) throw std::runtime_error(error);
    d = mj_makeData(m);
    mj_forward(m, d);
  }
  ~Model()
  {
    mj_deleteData(d);
    mj_deleteModel(m);
  }
  int geom(const char * name) const { return mj_name2id(m, mjOBJ_GEOM, name); }
  int body(const char * name) const { return mj_name2id(m, mjOBJ_BODY, name); }
};

// One ray from (0, 0, 1) along +x through the tree and MuJoCo: the geom it returns.
int cast_east(const Model & model, const mid360::StaticBvh & tree, int bodyexclude = -1)
{
  const mjtNum origin[3] = {0, 0, 1}, vec[3] = {1, 0, 0};
  int geom = -1;
  mjtNum dist = -1;
  mid360::cast_rays(model.m, model.d, origin, vec, 1, &tree, 70.0, bodyexclude, &geom, &dist);
  return geom;
}
}  // namespace

TEST(Cast, TreeAndMujocoAgree)
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(MID360_TEST_DATA "/scene.xml", nullptr, error, sizeof error);
  ASSERT_NE(m, nullptr) << error;
  mjData * d = mj_makeData(m);
  mj_forward(m, d);
  const auto pattern = mid360::load_pattern(MID360_PATTERN_BIN);
  const int site = mj_name2id(m, mjOBJ_SITE, "lidar");
  const int count = 20000;
  std::vector<mjtNum> vec(3 * count);
  for (int k = 0; k < count; ++k) {
    for (int i = 0; i < 3; ++i) vec[3 * k + i] = pattern.directions[k](i);  // the site is aligned with the world
  }
  const mid360::StaticBvh tree(m, d);
  std::vector<int> g_tree(count);
  std::vector<mjtNum> t_tree(count);
  mid360::cast_rays(m, d, d->site_xpos + 3 * site, vec.data(), count, &tree, 70.0, -1, g_tree.data(), t_tree.data());
  int hits = 0;
  for (int k = 0; k < count; ++k) {  // against MuJoCo's own mj_ray, one ray at a time
    int geom = -1;
    const mjtNum dist = mj_ray(m, d, d->site_xpos + 3 * site, vec.data() + 3 * k, nullptr, 1, -1, &geom, nullptr);
    ASSERT_EQ(g_tree[k], geom) << k;
    if (geom >= 0) {
      ASSERT_NEAR(t_tree[k], dist, 1e-9) << k;
      ++hits;
    }
  }
  EXPECT_GT(hits, 15000);  // the yard is closed but for the gap between the walls and the roof
  mj_deleteData(d);
  mj_deleteModel(m);
}

TEST(Cast, ExactTiesGoToTheLowerGeomId)
{
  // a static box and a mocap box in the same place: the ray meets both at the same distance, one through the tree and
  // one through MuJoCo; the lower id wins either way round
  const Model static_first(R"(<mujoco><worldbody><geom name="fixed" type="box" pos="3 0 1" size="0.1 1 1"/>
    <body name="moving" mocap="true" pos="3 0 1"><geom name="mover" type="box" size="0.1 1 1"/></body>
    </worldbody></mujoco>)");
  EXPECT_EQ(cast_east(static_first, mid360::StaticBvh(static_first.m, static_first.d)), static_first.geom("fixed"));
  const Model mocap_first(R"(<mujoco><worldbody>
    <body name="moving" mocap="true" pos="3 0 1"><geom name="mover" type="box" size="0.1 1 1"/></body>
    <body name="mast" pos="3 0 1"><geom name="fixed" type="box" size="0.1 1 1"/></body>
    </worldbody></mujoco>)");
  ASSERT_LT(mocap_first.geom("mover"), mocap_first.geom("fixed"));
  EXPECT_EQ(cast_east(mocap_first, mid360::StaticBvh(mocap_first.m, mocap_first.d)), mocap_first.geom("mover"));
}

TEST(Cast, WithTheTreeMujocoSkipsTheStaticGeoms)
{
  // the tree is built with the near box moved far away: if MuJoCo also cast against the static geoms, the ray would
  // still stop at the near box
  const Model model(R"(<mujoco><worldbody><geom name="near" type="box" pos="3 0 1" size="0.1 1 1"/>
    <geom name="far" type="box" pos="6 0 1" size="0.1 1 1"/></worldbody></mujoco>)");
  mjData * moved = mj_copyData(nullptr, model.m, model.d);
  moved->geom_xpos[3 * model.geom("near")] += 100.0;
  const mid360::StaticBvh tree(model.m, moved);
  mj_deleteData(moved);
  EXPECT_EQ(cast_east(model, tree), model.geom("far"));
}

TEST(Cast, TheTreeMustLeaveOutTheExcludedStaticBody)
{
  const Model model(R"(<mujoco><worldbody><geom name="far" type="box" pos="6 0 1" size="0.1 1 1"/>
    <body name="mast" pos="3 0 1"><geom name="housing" type="box" size="0.1 1 1"/></body></worldbody></mujoco>)");
  const int mast = model.body("mast");
  EXPECT_THROW(cast_east(model, mid360::StaticBvh(model.m, model.d), mast), std::invalid_argument);
  EXPECT_THROW(cast_east(model, mid360::StaticBvh(model.m, model.d, mast)), std::invalid_argument);
  EXPECT_EQ(cast_east(model, mid360::StaticBvh(model.m, model.d, mast), mast), model.geom("far"));
}

TEST(Cast, MujocoPathMatchesMjRayForOffsetVisualGeoms)
{
  // a link with a small colliding sphere and a larger visual-only box 1.2 m away from it (a common robot model): MuJoCo
  // before 4.2.0 culled such geoms in mj_multiRay and missed hits that mj_ray finds
  const Model model(R"(<mujoco><worldbody><geom name="ground" type="plane" size="0 0 0.05"/>
    <body name="link" mocap="true" pos="2 0 1"><geom name="collider" type="sphere" size="0.05"/>
      <geom name="visual" type="box" pos="0 1.2 0" size="0.3 0.3 0.3" contype="0" conaffinity="0"/></body>
    </worldbody></mujoco>)");
  const auto pattern = mid360::load_pattern(MID360_PATTERN_BIN);
  const int count = 20000;
  std::vector<mjtNum> vec(3 * count);
  for (int k = 0; k < count; ++k) {
    for (int i = 0; i < 3; ++i) vec[3 * k + i] = pattern.directions[k](i);
  }
  const mjtNum origin[3] = {0, 0, 1};
  std::vector<int> geom(count);
  std::vector<mjtNum> dist(count);
  mid360::cast_rays(model.m, model.d, origin, vec.data(), count, nullptr, 70.0, -1, geom.data(), dist.data());
  int on_visual = 0;
  for (int k = 0; k < count; ++k) {
    int expected = -1;
    const mjtNum d = mj_ray(model.m, model.d, origin, vec.data() + 3 * k, nullptr, 1, -1, &expected, nullptr);
    ASSERT_EQ(geom[k], expected) << k;
    if (expected >= 0) ASSERT_NEAR(dist[k], d, 1e-9) << k;
    on_visual += expected == model.geom("visual");
  }
  EXPECT_GT(on_visual, 50);
}
