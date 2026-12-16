#include "mid360/cast.hpp"

#include <vector>

namespace mid360
{
void cast_rays(const mjModel * m, mjData * d, const mjtNum origin[3], const mjtNum * vec, int count,
               const StaticBvh * tree, mjtNum cutoff, int bodyexclude, int * geomid, mjtNum * dist)
{
  thread_local std::vector<mjtNum> normal;
  normal.resize(3 * static_cast<size_t>(count));
  // with the tree, MuJoCo casts against the geoms not welded to the world only
  mj_multiRay(m, d, origin, vec, nullptr, tree ? 0 : 1, bodyexclude, geomid, dist, normal.data(), count, cutoff);
  if (!tree) return;
  const Eigen::Map<const Eigen::Vector3d> o(origin);
  for (int k = 0; k < count; ++k) {
    int geom = -1;
    const double hit = tree->ray(o, Eigen::Map<const Eigen::Vector3d>(vec + 3 * k), geom);
    if (geom >= 0 && (geomid[k] < 0 || hit < dist[k] || (hit == dist[k] && geom < geomid[k]))) {
      dist[k] = hit;
      geomid[k] = geom;
    }
  }
}
}  // namespace mid360
