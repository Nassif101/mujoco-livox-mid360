#include "mid360/lidar.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "mid360/cast.hpp"
#include "mid360/noise.hpp"

namespace mid360
{
Lidar::Lidar(LidarParams params, ScanPattern pattern)
: Lidar(params, std::make_shared<const ScanPattern>(std::move(pattern)))
{
}

Lidar::Lidar(LidarParams params, std::shared_ptr<const ScanPattern> pattern) : params_(params), pattern_(std::move(pattern))
{
  if (!pattern_ || pattern_->directions.empty()) throw std::invalid_argument("Lidar: the scan pattern is empty");
  const auto bad = [](const std::string & what) { return std::invalid_argument("Lidar: " + what); };
  if (!(params_.rate_hz > 0.0 && std::isfinite(params_.rate_hz))) throw bad("rate must be positive and finite");
  if (params_.points_per_scan <= 0) throw bad("points_per_scan must be positive");
  if (params_.points_per_scan > static_cast<int>(pattern_->directions.size())) {
    throw bad("points_per_scan exceeds the pattern's " + std::to_string(pattern_->directions.size()) + " directions");
  }
  if (!(params_.min_range_m >= 0.0 && params_.min_range_m < params_.max_range_m && std::isfinite(params_.max_range_m))) {
    throw bad("the range needs 0 <= min_range < max_range, both finite");
  }
  if (!(params_.sigma_m >= 0.0 && std::isfinite(params_.sigma_m))) throw bad("sigma must be non-negative and finite");
  if (!(params_.dropout >= 0.0 && params_.dropout < 1.0)) throw bad("dropout must lie in [0, 1)");
}

void Lidar::attach(const mjModel * m, const mjData * d, uint64_t seed, double t)
{
  if (params_.site < 0 || params_.site >= m->nsite) {
    throw std::invalid_argument("Lidar: site " + std::to_string(params_.site) + " is not a site of the model");
  }
  if (params_.exclude_body < -1 || params_.exclude_body >= m->nbody) {
    throw std::invalid_argument("Lidar: exclude_body " + std::to_string(params_.exclude_body) +
                                " is not a body of the model");
  }
  if (params_.exclude_body == 0) {
    throw std::invalid_argument("Lidar: exclude_body 0 is the world body: excluding it hides every world geom");
  }
  // built first: a failure leaves the lidar as it was
  std::shared_ptr<const StaticBvh> tree;
  if (params_.tree == TreeUse::On ||
      (params_.tree == TreeUse::Auto && StaticBvh::supports(m, params_.exclude_body))) {
    tree = std::make_shared<const StaticBvh>(m, d, params_.exclude_body);  // throws naming an unsupported geom
  }
  tree_ = std::move(tree);
  attached_ = true;
  seed32_ = static_cast<uint32_t>(seed ^ (seed >> 32));
  scan_ = 0;
  window_ = 0;
  cast_ = 0;
  t_start_ = t;
  current_ = Scan{};
  done_.clear();
}

void Lidar::advance(const mjModel * m, mjData * d, double t)
{
  if (!attached_) throw std::logic_error("Lidar: advance before attach");
  const double period = 1.0 / params_.rate_hz;
  const auto timed_cast = [&](int first, int count) {
    const auto t0 = std::chrono::steady_clock::now();
    cast(m, d, first, count, t);
    current_.cast_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };
  if (params_.mode == ScanMode::Instant) {
    if (t - t_start_ >= period * (1.0 - 1e-6)) {  // the whole scan from the pose now (relative: late times round)
      timed_cast(0, params_.points_per_scan);
      finish(t);
    }
    return;
  }
  // sweep: the rays due by t, at points_per_scan per period, from the pose now; the last ray only once the period is
  // over (rounding must not end a scan of few points early)
  const int n = params_.points_per_scan;
  const double elapsed = t - t_start_;
  const bool over = elapsed >= period * (1.0 - 1e-6);  // relative: time accumulated far from zero rounds per step
  const int due = over ? n : std::min(n - 1, static_cast<int>(std::lround(elapsed / period * n)));
  if (due > cast_) timed_cast(cast_, due - cast_);
  if (cast_ >= params_.points_per_scan) finish(t);
}

std::optional<Scan> Lidar::take_scan()
{
  if (done_.empty()) return std::nullopt;
  Scan out = std::move(done_.front());
  done_.pop_front();
  return out;
}

void Lidar::cast(const mjModel * m, mjData * d, int first, int count, double t)
{
  const int site = params_.site;
  const Eigen::Map<const Eigen::Vector3d> origin(d->site_xpos + 3 * site);
  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(d->site_xmat + 9 * site);
  vec_.resize(3 * static_cast<size_t>(count));
  dist_.resize(count);
  geomid_.resize(count);
  const long size = static_cast<long>(pattern_->directions.size());
  for (int k = 0; k < count; ++k) {
    const Eigen::Vector3d dir = R * pattern_->directions[(window_ + first + k) % size];
    for (int i = 0; i < 3; ++i) vec_[3 * k + i] = dir(i);
  }
  cast_rays(m, d, origin.data(), vec_.data(), count, tree_.get(), params_.max_range_m, params_.exclude_body,
            geomid_.data(), dist_.data());
  CastBatch batch;
  batch.t = t;
  batch.first_point = static_cast<int>(current_.points.size());
  batch.first_ray = first;
  batch.rays = count;
  batch.sensor_position = origin;
  batch.sensor_rotation = Eigen::Quaterniond(Eigen::Matrix3d(R)).normalized();
  const float min_r = static_cast<float>(params_.min_range_m), max_r = static_cast<float>(params_.max_range_m);
  const float sigma = static_cast<float>(params_.sigma_m);
  for (int k = 0; k < count; ++k) {
    ++current_.rays;
    if (geomid_[k] < 0 || dist_[k] < 0.0) continue;  // no hit within the range
    const int ray = first + k;
    const float distance = static_cast<float>(dist_[k]);
    const float noised = sigma > 0.0f ? distance + range_noise(seed32_, scan_, ray, sigma) : distance;
    // the range before and after the noise must lie strictly inside (min, max)
    if (!(min_r < distance && distance < max_r && min_r < noised && noised < max_r)) continue;
    if (params_.dropout > 0.0 && uniform(seed32_, scan_, ray) < params_.dropout) continue;
    const Eigen::Vector3d local = pattern_->directions[(window_ + ray) % size];
    current_.points.push_back((local * static_cast<double>(noised)).cast<float>());
    current_.dt.push_back(static_cast<float>(t - t_start_));
    current_.ray.push_back(ray);
    current_.geom.push_back(geomid_[k]);
  }
  batch.points = static_cast<int>(current_.points.size()) - batch.first_point;
  current_.batches.push_back(batch);
  cast_ = first + count;
}

void Lidar::finish(double t)
{
  current_.scan = scan_;
  current_.t_start = t_start_;
  current_.t_end = t;
  done_.push_back(std::move(current_));
  current_ = Scan{};
  ++scan_;
  window_ = (window_ + params_.points_per_scan) % static_cast<long>(pattern_->directions.size());
  cast_ = 0;
  t_start_ = t;
}
}  // namespace mid360
