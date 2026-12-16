// The shared ray cast: with the static tree it returns the geoms MuJoCo's own casting returns among every geom, at the
// same distances up to rounding (the tree reproduces mj_ray exactly; MuJoCo 4.1.0's batched mj_multiRay can differ from
// mj_ray in the last bits).
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <vector>

#include "mid360/cast.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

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
  std::vector<int> g_tree(count), g_mj(count);
  std::vector<mjtNum> t_tree(count), t_mj(count);
  mid360::cast_rays(m, d, d->site_xpos + 3 * site, vec.data(), count, &tree, 70.0, -1, g_tree.data(), t_tree.data());
  mid360::cast_rays(m, d, d->site_xpos + 3 * site, vec.data(), count, nullptr, 70.0, -1, g_mj.data(), t_mj.data());
  int hits = 0;
  for (int k = 0; k < count; ++k) {
    ASSERT_EQ(g_tree[k], g_mj[k]) << k;
    if (g_mj[k] >= 0) {
      ASSERT_NEAR(t_tree[k], t_mj[k], 1e-9) << k;
      ++hits;
    }
  }
  EXPECT_GT(hits, 5000);  // the yard has no roof: the upward rays hit nothing
  mj_deleteData(d);
  mj_deleteModel(m);
}
