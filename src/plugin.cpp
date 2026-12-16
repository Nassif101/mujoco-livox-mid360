// The MuJoCo sensor plugin "mujoco_livox_mid360.lidar": a mid360::Lidar on a site, its latest completed scan in the
// sensor's data.
//
//   <extension><plugin plugin="mujoco_livox_mid360.lidar"/></extension>
//   <sensor><plugin name="mid360" plugin="mujoco_livox_mid360.lidar" objtype="site" objname="lidar">
//     <config key="points_per_scan" value="20000"/></plugin></sensor>
//
// sensordata (dimension 4 + 5 * points_per_scan): [scan index, t_start, t_end, n_points], then per point
// [x, y, z, dt, geom] in the site's frame at the point's cast time; unused slots hold zeros and geom -1. Before the
// first scan completes, the header is all zeros.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

namespace
{
constexpr const char * kName = "mujoco_livox_mid360.lidar";
constexpr const char * kAttributes[] = {"pattern", "points_per_scan", "rate",  "min_range",           "max_range",
                                        "sigma",   "dropout",         "seed",  "mode",                "tree",
                                        "exclude_parent_body",        "visualize_points"};

// The attribute's text, or `fallback` when the model does not set it.
std::string attribute(const mjModel * m, int instance, const char * key, const std::string & fallback)
{
  const char * value = mj_getPluginConfig(m, instance, key);
  return value && *value ? std::string(value) : fallback;
}

double number(const mjModel * m, int instance, const char * key, double fallback)
{
  const auto text = attribute(m, instance, key, "");
  if (text.empty()) return fallback;
  size_t used = 0;
  double value = 0.0;
  try {
    value = std::stod(text, &used);
  } catch (const std::exception &) {
    used = 0;
  }
  if (used != text.size() || !std::isfinite(value)) {
    throw std::invalid_argument(std::string("attribute ") + key + " is not a number: " + text);
  }
  return value;
}

int integer(const mjModel * m, int instance, const char * key, int fallback)
{
  const double value = number(m, instance, key, fallback);
  if (value != std::floor(value) || value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(std::string("attribute ") + key + " is not an integer");
  }
  return static_cast<int>(value);
}

// The pattern file: the attribute, else the installed pattern, else the build tree's.
std::string pattern_path(const mjModel * m, int instance)
{
  const auto path = attribute(m, instance, "pattern", "");
  if (!path.empty()) return path;
  if (std::ifstream(MID360_INSTALLED_PATTERN).good()) return MID360_INSTALLED_PATTERN;
  return MID360_BUILD_PATTERN;
}

// Patterns are loaded once per path and shared by every lidar and mjData.
std::shared_ptr<const mid360::ScanPattern> shared_pattern(const std::string & path)
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<const mid360::ScanPattern>> cache;
  const std::lock_guard<std::mutex> lock(mutex);
  if (auto pattern = cache[path].lock()) return pattern;
  auto pattern = std::make_shared<const mid360::ScanPattern>(mid360::load_pattern(path));
  cache[path] = pattern;
  return pattern;
}

// The plugin instance's sensor: exactly one, on a site.
int sensor_of(const mjModel * m, int instance)
{
  int found = -1;
  for (int i = 0; i < m->nsensor; ++i) {
    if (m->sensor_type[i] != mjSENS_PLUGIN || m->sensor_plugin[i] != instance) continue;
    if (found >= 0) throw std::invalid_argument("one plugin instance serves one sensor");
    if (m->sensor_objtype[i] != mjOBJ_SITE) throw std::invalid_argument("the sensor must be attached to a site");
    found = i;
  }
  if (found < 0) throw std::invalid_argument("the plugin instance has no sensor");
  return found;
}

struct Instance
{
  Instance(int sensor, uint64_t seed, int visualize_points, mid360::Lidar lidar)
  : sensor(sensor), seed(seed), visualize_points(visualize_points), lidar(std::move(lidar))
  {
  }

  int sensor = -1;
  uint64_t seed = 0;
  int visualize_points = 2000;
  mid360::Lidar lidar;
  bool attached = false;
  double last_time = 0.0;
  std::optional<mid360::Scan> latest;  // for visualize

  static Instance create(const mjModel * m, int instance)
  {
    const int sensor = sensor_of(m, instance);
    mid360::LidarParams p;
    p.site = m->sensor_objid[sensor];
    p.points_per_scan = integer(m, instance, "points_per_scan", p.points_per_scan);
    p.rate_hz = number(m, instance, "rate", p.rate_hz);
    p.min_range_m = number(m, instance, "min_range", p.min_range_m);
    p.max_range_m = number(m, instance, "max_range", p.max_range_m);
    p.sigma_m = number(m, instance, "sigma", p.sigma_m);
    p.dropout = number(m, instance, "dropout", p.dropout);
    const auto mode = attribute(m, instance, "mode", "sweep");
    if (mode != "sweep" && mode != "instant") throw std::invalid_argument("attribute mode must be sweep or instant: " + mode);
    p.mode = mode == "sweep" ? mid360::ScanMode::Sweep : mid360::ScanMode::Instant;
    const auto tree = attribute(m, instance, "tree", "auto");
    if (tree != "auto" && tree != "on" && tree != "off") throw std::invalid_argument("attribute tree must be auto, on or off");
    p.tree = tree == "on" ? mid360::TreeUse::On : tree == "off" ? mid360::TreeUse::Off : mid360::TreeUse::Auto;
    const auto exclude = attribute(m, instance, "exclude_parent_body", "false");
    if (exclude != "true" && exclude != "false") throw std::invalid_argument("attribute exclude_parent_body must be true or false");
    if (exclude == "true") p.exclude_body = m->site_bodyid[p.site];
    const int seed = integer(m, instance, "seed", 0);
    if (seed < 0) throw std::invalid_argument("attribute seed must be non-negative");
    const int visualize = integer(m, instance, "visualize_points", 2000);
    if (visualize < 0) throw std::invalid_argument("attribute visualize_points must be non-negative");
    const auto path = pattern_path(m, instance);
    std::shared_ptr<const mid360::ScanPattern> pattern;
    try {
      pattern = shared_pattern(path);
    } catch (const std::exception & error) {
      throw std::invalid_argument(std::string("attribute pattern: ") + error.what());
    }
    return Instance{sensor, static_cast<uint64_t>(seed), visualize, mid360::Lidar(p, pattern)};
  }

  // The latest completed scan into the sensor's data.
  void write(const mjModel * m, mjData * d, const mid360::Scan & scan) const
  {
    mjtNum * out = d->sensordata + m->sensor_adr[sensor];
    const int capacity = (m->sensor_dim[sensor] - 4) / 5;
    const int n = std::min(capacity, static_cast<int>(scan.points.size()));
    out[0] = scan.scan;
    out[1] = scan.t_start;
    out[2] = scan.t_end;
    out[3] = n;
    for (int i = 0; i < capacity; ++i) {
      mjtNum * point = out + 4 + 5 * i;
      if (i < n) {
        point[0] = scan.points[i].x();
        point[1] = scan.points[i].y();
        point[2] = scan.points[i].z();
        point[3] = scan.dt[i];
        point[4] = scan.geom[i];
      } else {
        point[0] = point[1] = point[2] = point[3] = 0.0;
        point[4] = -1.0;
      }
    }
  }

  void compute(const mjModel * m, mjData * d)
  {
    const double t = d->time;
    // the first compute, or time going backwards (a reset): a new run from now
    if (!attached || t < last_time) {
      lidar.attach(m, d, seed, t);
      attached = true;
      last_time = t;
      return;
    }
    if (t == last_time) return;  // mj_forward again at the same time: nothing is due
    lidar.advance(m, d, t, t - last_time);
    last_time = t;
    while (auto scan = lidar.take_scan()) {
      write(m, d, *scan);
      latest = std::move(*scan);
    }
  }

  void visualize(const mjvOption * opt, mjvScene * scn) const
  {
    if (!latest || visualize_points == 0 || !(opt->flags[mjVIS_RANGEFINDER])) return;
    const auto & scan = *latest;
    const size_t n = scan.points.size();
    const size_t stride = std::max<size_t>(1, (n + visualize_points - 1) / visualize_points);
    const float rgba[4] = {1.0f, 0.55f, 0.1f, 1.0f};
    const mjtNum size[3] = {0.015, 0.0, 0.0};
    for (const auto & batch : scan.batches) {
      for (int i = batch.first_point; i < batch.first_point + batch.points; ++i) {
        if (i % stride != 0) continue;
        if (scn->ngeom >= scn->maxgeom) return;
        const Eigen::Vector3d world = batch.sensor_position + batch.sensor_rotation * scan.points[i].cast<double>();
        mjvGeom * geom = scn->geoms + scn->ngeom++;
        mjv_initGeom(geom, mjGEOM_SPHERE, size, world.data(), nullptr, rgba);
        geom->category = mjCAT_DECOR;
      }
    }
  }
};

Instance * of(const mjData * d, int instance) { return reinterpret_cast<Instance *>(d->plugin_data[instance]); }

void register_plugin()
{
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = kName;
  plugin.capabilityflags |= mjPLUGIN_SENSOR;
  plugin.nattribute = sizeof(kAttributes) / sizeof(kAttributes[0]);
  plugin.attributes = kAttributes;
  plugin.needstage = mjSTAGE_POS;
  plugin.nstate = +[](const mjModel *, int) { return 0; };
  plugin.nsensordata = +[](const mjModel * m, int instance, int) {
    // an invalid value fails in init, which names it
    try {
      return 4 + 5 * std::max(1, integer(m, instance, "points_per_scan", 20000));
    } catch (const std::exception &) {
      return 4 + 5;
    }
  };
  plugin.init = +[](const mjModel * m, mjData * d, int instance) {
    try {
      d->plugin_data[instance] = reinterpret_cast<uintptr_t>(new Instance(Instance::create(m, instance)));
      return 0;
    } catch (const std::exception & error) {
      mju_warning("%s: %s", kName, error.what());
      return -1;
    }
  };
  plugin.destroy = +[](mjData * d, int instance) {
    delete of(d, instance);
    d->plugin_data[instance] = 0;
  };
  plugin.copy = +[](mjData * dest, const mjModel *, const mjData * src, int instance) {
    delete of(dest, instance);
    dest->plugin_data[instance] = reinterpret_cast<uintptr_t>(new Instance(*of(src, instance)));
  };
  plugin.reset = +[](const mjModel *, mjtNum *, void * plugin_data, int) {
    auto * instance = reinterpret_cast<Instance *>(plugin_data);
    instance->attached = false;
    instance->latest.reset();
  };
  plugin.compute = +[](const mjModel * m, mjData * d, int instance, int) {
    try {
      of(d, instance)->compute(m, d);
    } catch (const std::exception & error) {
      mju_warning("%s: %s", kName, error.what());
    }
  };
  plugin.visualize = +[](const mjModel *, mjData * d, const mjvOption * opt, mjvScene * scn, int instance) {
    of(d, instance)->visualize(opt, scn);
  };
  mjp_registerPlugin(&plugin);
}
}  // namespace

mjPLUGIN_LIB_INIT(mujoco_livox_mid360)
{
  register_plugin();
}
