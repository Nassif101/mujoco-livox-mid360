#pragma once
// One batch of rays from one origin, as MuJoCo's mj_multiRay casts them among every geom, optionally with the static
// tree answering for the static geoms (the nearer hit wins; an exact tie goes to the lower geom id, as MuJoCo decides).
#include <mujoco/mujoco.h>

#include "mid360/static_bvh.hpp"

namespace mid360
{
// `vec`: count unit directions in the world frame (3 x count). Writes each ray's nearest geom and distance (-1 and -1
// for none). `cutoff` only lets MuJoCo skip geoms whose bounding sphere lies wholly beyond it: either path can return
// hits beyond it (planes are never skipped; the tree ignores it), so the caller applies its own range rule.
// `bodyexclude` (-1: none) is passed to MuJoCo's casting; when it names a static body, the tree must have been built
// leaving that body out, and the other way round. Throws std::invalid_argument when they differ.
void cast_rays(const mjModel * m, mjData * d, const mjtNum origin[3], const mjtNum * vec, int count,
               const StaticBvh * tree, mjtNum cutoff, int bodyexclude, int * geomid, mjtNum * dist);
}  // namespace mid360
