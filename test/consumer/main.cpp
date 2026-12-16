// The README's C++ loop: a lidar stepped with the model for 1 s. Prints the scans and exits 0 when there are nine (the
// tenth completes at 1 s, after the last step).
#include <mujoco/mujoco.h>

#include <cstdio>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

int main()
{
  char error[1000] = "";
  mjModel * m = mj_loadXML(SCENE, nullptr, error, sizeof error);
  if (!m) {
    std::printf("%s\n", error);
    return 1;
  }
  mjData * d = mj_makeData(m);
  mid360::LidarParams params;
  params.site = mj_name2id(m, mjOBJ_SITE, "lidar");
  params.exclude_body = m->site_bodyid[params.site];
  mid360::Lidar lidar(params, mid360::load_pattern(PATTERN));
  mj_forward(m, d);
  lidar.attach(m, d, 7, d->time);
  int scans = 0;
  while (d->time < 1.0) {
    mj_step1(m, d);
    lidar.advance(m, d, d->time);
    mj_step2(m, d);
    while (auto scan = lidar.take_scan()) ++scans;
  }
  std::printf("%d scans\n", scans);
  mj_deleteData(d);
  mj_deleteModel(m);
  return scans == 9 ? 0 : 1;
}
