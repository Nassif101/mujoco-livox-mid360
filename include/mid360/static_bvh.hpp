#pragma once
// A bounding volume hierarchy over the model's static geometry: the boxes and planes of bodies welded to the world
// (MuJoCo's own "static"), built once per model. Leaves test the ray exactly as MuJoCo's ray_box and ray_plane do, so a
// hit equals mj_ray's; the tree only skips geoms the ray cannot hit, or cannot hit before a nearer one. It applies no
// geomgroup filter; a static body to exclude (as mj_ray's bodyexclude does) is left out when the tree is built.
#include <vector>

#include <Eigen/Core>
#include <mujoco/mujoco.h>

namespace mid360
{
class StaticBvh
{
public:
  // Whether every visible static geom of `m`, apart from those of `exclude_body`, is a box or a plane (the geoms the
  // tree takes).
  static bool supports(const mjModel * m, int exclude_body = -1) { return first_unsupported(m, exclude_body) < 0; }
  // The first visible static geom (apart from those of `exclude_body`) that is neither a box nor a plane, or -1.
  static int first_unsupported(const mjModel * m, int exclude_body = -1);
  // The static geoms of `m` at their poses in `d` (kinematics computed), apart from those of `exclude_body` (-1: none).
  // Throws std::runtime_error for a visible static geom that is neither a box nor a plane.
  StaticBvh(const mjModel * m, const mjData * d, int exclude_body = -1);

  // The nearest hit along origin + t dir (t >= 0), as mj_ray would return it among the static geoms: the distance and
  // the geom, or -1 and geom -1.
  double ray(const Eigen::Vector3d & origin, const Eigen::Vector3d & dir, int & geom) const;

  int geoms() const { return static_cast<int>(boxes_.size() + planes_.size()); }
  // The static body left out (-1: none; a body that is not static leaves nothing out and reads -1).
  int excluded_body() const { return excluded_body_; }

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

  int excluded_body_ = -1;

  std::vector<Box> boxes_, planes_;
  std::vector<Node> nodes_;
};
}  // namespace mid360
