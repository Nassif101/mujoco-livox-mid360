#pragma once
// One batch of rays from one origin, as MuJoCo's mj_multiRay casts them among every geom, optionally with the static
// tree answering for the static geoms (the nearer hit wins; an exact tie goes to the lower geom id, as MuJoCo decides).
#include <mujoco/mujoco.h>

#include "mid360/static_bvh.hpp"

namespace mid360
{
// `vec`: count unit directions in the world frame (3 x count). Writes each ray's nearest geom and distance (-1 and -1
// for none) within `cutoff`; the tree path also returns hits beyond it, for the caller's range rule. `bodyexclude`
// (-1: none) is passed to MuJoCo's casting; the tree must not hold geoms of that body.
void cast_rays(const mjModel * m, mjData * d, const mjtNum origin[3], const mjtNum * vec, int count,
               const StaticBvh * tree, mjtNum cutoff, int bodyexclude, int * geomid, mjtNum * dist);
}  // namespace mid360
