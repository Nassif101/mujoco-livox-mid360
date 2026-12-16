#pragma once
// A bounding volume hierarchy over the model's static geometry: the boxes and planes of bodies welded to the world
// (MuJoCo's own "static"), built once per model. Leaves test the ray exactly as MuJoCo's ray_box and ray_plane do, so a
// hit equals mj_ray's; the tree only skips geoms the ray cannot hit, or cannot hit before a nearer one. It applies no
// geomgroup filter and no excluded body: a caller that excludes a static body must not use it (mid360::Lidar does not).
#include <vector>

#include <Eigen/Core>
#include <mujoco/mujoco.h>

namespace mid360
{
class StaticBvh
{
public:
  // Whether every visible static geom of `m` is a box or a plane (the geoms the tree takes).
  static bool supports(const mjModel * m);
  // The static geoms of `m` at their poses in `d` (kinematics computed). Throws std::runtime_error for a visible static
  // geom that is neither a box nor a plane.
  StaticBvh(const mjModel * m, const mjData * d);

  // The nearest hit along origin + t dir (t >= 0), as mj_ray would return it among the static geoms: the distance and
  // the geom, or -1 and geom -1.
  double ray(const Eigen::Vector3d & origin, const Eigen::Vector3d & dir, int & geom) const;

  int geoms() const { return static_cast<int>(boxes_.size() + planes_.size()); }

private:
  struct Box
  {
    int geom;
    double pos[3], mat[9], size[3];
    Eigen::Vector3d lo = Eigen::Vector3d::Zero(), hi = Eigen::Vector3d::Zero();  // axis-aligned bounds (boxes)
  };
  struct Node
  {
    Eigen::Vector3d lo, hi;
    int left = -1, right = -1, first = 0, count = 0;  // children, or a leaf's range in boxes_
  };
  int build(int first, int count);

  std::vector<Box> boxes_, planes_;
  std::vector<Node> nodes_;
};
}  // namespace mid360
