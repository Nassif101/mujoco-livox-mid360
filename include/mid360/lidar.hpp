#pragma once
// The Livox Mid-360 in MuJoCo: Livox's scan pattern, a window of points_per_scan directions per scan advancing through
// it, ray casts against the model's geoms (the static tree for the static ones when it can), range rules, seeded
// per-point noise and dropouts, and the geom each point hit.
#include <mujoco/mujoco.h>

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace mid360
{
// sweep: every advance casts the rays due since the last one from the sensor's pose then (a real Mid-360's motion
// distortion); instant: a whole scan at once when it is due.
enum class ScanMode { Sweep, Instant };

// auto: the static tree when every static geom (the excluded body's aside) is a box or a plane; on: the tree or an
// error; off: MuJoCo's casting for every geom.
enum class TreeUse { Auto, On, Off };

struct LidarParams
{
  int site = -1;  // the model's site the sensor sits at (its frame: x forward, y left, z up)
  double rate_hz = 10.0;
  int points_per_scan = 20000;
  double min_range_m = 0.1, max_range_m = 70.0;  // a return counts strictly inside (min, max), before and after noise
  double sigma_m = 0.02;                         // Gaussian range noise
  double dropout = 0.0;                          // the share of returns dropped at random
  ScanMode mode = ScanMode::Sweep;
  TreeUse tree = TreeUse::Auto;
  int exclude_body = -1;  // a body whose geoms the rays pass through (-1: none; not 0, the world)
};

// One cast of a scan's rays: points [first_point, first_point + points) and rays [first_ray, first_ray + rays), cast
// at time t from the sensor's pose then (world frame).
struct CastBatch
{
  double t = 0.0;
  int first_point = 0, points = 0;
  int first_ray = 0, rays = 0;
  Eigen::Vector3d sensor_position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond sensor_rotation = Eigen::Quaterniond::Identity();
};

// One scan: its points in the sensor frame at their cast time, each with its time offset from t_start, its ray index
// within the scan (the noise index) and the geom it hit. Rays without a return leave no point.
struct Scan
{
  uint32_t scan = 0;
  double t_start = 0.0, t_end = 0.0;
  int rays = 0;
  std::vector<CastBatch> batches;  // in cast order; they partition the points
  std::vector<Eigen::Vector3f> points;
  std::vector<float> dt;
  std::vector<int> ray;
  std::vector<int> geom;
  double cast_s = 0.0;  // wall time spent casting this scan's rays
};

class Lidar
{
public:
  // Throws std::invalid_argument naming the parameter for a non-positive or infinite rate, a non-positive
  // points_per_scan or one above the pattern's size, min_range_m >= max_range_m, a negative or infinite range, a
  // negative or infinite sigma_m, or dropout outside [0, 1).
  Lidar(LidarParams params, ScanPattern pattern);
  // The same with a shared pattern: copies of a lidar (and lidars of several mjData) share its directions.
  Lidar(LidarParams params, std::shared_ptr<const ScanPattern> pattern);
  // A new run from time t on the model: scan 0, the window at the pattern's start, the first scan due at
  // t + 1 / rate. `d` holds the static geoms' poses (kinematics computed): the tree is built from them. Throws
  // std::invalid_argument for a site or exclude_body not in the model (or exclude_body 0, the world), and
  // std::runtime_error for TreeUse::On on a model the tree does not support (naming the geom). A failed attach leaves
  // the lidar as it was. Attach again to restart (after a reset, or when time goes backwards).
  void attach(const mjModel * m, const mjData * d, uint64_t seed, double t = 0.0);
  // Casts the rays due by time t from the sensor's pose in `d` (its kinematics must be current) and queues the scans
  // that complete. Sweep: the scan's first round(points_per_scan * (t - t_start) * rate) rays are due (the last one only
  // once the period is over), so each call casts the slice since the last one; a scan completes at the first call at or
  // after t_start + 1 / rate, and the next
  // starts there (with steps that do not divide the period, scans last up to one step longer). Instant: the whole scan
  // at the first call at or after t_start + 1 / rate. Time must not go backwards (attach again to restart). Throws
  // std::logic_error before attach.
  void advance(const mjModel * m, mjData * d, double t);
  // The oldest completed scan not yet taken. Scans queue (a caller reading less often than the rate loses none; one
  // never read keeps its memory, about 0.5 MB per 20000-point scan).
  std::optional<Scan> take_scan();
  bool uses_tree() const { return tree_ != nullptr; }
  const LidarParams & params() const { return params_; }

private:
  void cast(const mjModel * m, mjData * d, int first, int count, double t);
  void finish(double t);

  LidarParams params_;
  std::shared_ptr<const ScanPattern> pattern_;  // immutable, shared by copies
  std::shared_ptr<const StaticBvh> tree_;      // immutable, shared by copies
  bool attached_ = false;
  uint32_t seed32_ = 0;
  uint32_t scan_ = 0;
  long window_ = 0;  // the pattern index of the scan's first ray
  int cast_ = 0;     // rays cast in the current scan
  double t_start_ = 0.0;
  Scan current_;
  std::deque<Scan> done_;
  std::vector<mjtNum> vec_, dist_;
  std::vector<int> geomid_;
};
}  // namespace mid360
