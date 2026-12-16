// The MuJoCo sensor plugin "mujoco_livox_mid360.lidar": a mid360::Lidar on a site, its latest completed scan in the
// sensor's data.
//
//   <extension><plugin plugin="mujoco_livox_mid360.lidar"/></extension>
//   <sensor><plugin name="mid360" plugin="mujoco_livox_mid360.lidar" objtype="site" objname="lidar">
//     <config key="points_per_scan" value="20000"/></plugin></sensor>
//
// sensordata (dimension 4 + 5 * points_per_scan): [scan index, t_start, t_end, n_points], then per point
// [x, y, z, dt, geom] in the site's frame at the point's cast time; unused slots hold zeros and geom -1. Until the first
// scan of a run completes, the header is -1, 0, 0, 0 and every slot is unused.
//
// A run starts at the first computation, after a reset, when time goes backwards, and when it jumps forwards by more
// than a scan period (or the timestep, if longer) plus half a timestep; the first such jump warns. The lidar keeps no MuJoCo state (nstate 0): mj_getState and
// mj_setState do not save or restore it; setting another time starts a new run.
//
// The pattern attribute's path is read as given (a relative path from the working directory). Without it the plugin
// looks for mid360.bin next to its own library, then in ../share/mujoco_livox_mid360/ from there, then where it was
// installed, then in its build tree.
#include <mujoco/mujoco.h>

#include <dlfcn.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace
{
constexpr const char * kName = "mujoco_livox_mid360.lidar";
constexpr int kMaxPoints = 800000;  // the Mid-360 pattern's directions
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
  double value = 0.0;  // from_chars: the C locale's numbers whatever the process's locale
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc() || end != text.data() + text.size() || !std::isfinite(value)) {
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

// The directory of this plugin's library file.
std::string library_directory()
{
  Dl_info info;
  if (!dladdr(reinterpret_cast<void *>(&library_directory), &info) || !info.dli_fname) return "";
  const std::string file = info.dli_fname;
  const auto slash = file.rfind('/');
  return slash == std::string::npos ? "." : file.substr(0, slash);
}

// The pattern file: the attribute, else the first of the default places that holds one.
std::string pattern_path(const mjModel * m, int instance)
{
  const auto path = attribute(m, instance, "pattern", "");
  if (!path.empty()) return path;
  std::vector<std::string> places;
  const auto here = library_directory();
  if (!here.empty()) {
    places.push_back(here + "/mid360.bin");
    places.push_back(here + "/../share/mujoco_livox_mid360/mid360.bin");
  }
  places.push_back(MID360_INSTALLED_PATTERN);
  places.push_back(MID360_BUILD_PATTERN);
  std::string looked;
  for (const auto & place : places) {
    if (std::ifstream(place).good()) return place;
    looked += (looked.empty() ? "" : ", ") + place;
  }
  throw std::invalid_argument("attribute pattern not set and no mid360.bin found (looked in " + looked + ")");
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
  bool warned = false;       // one warning per run for a failing computation
  bool jump_warned = false;  // one warning per instance for a forward jump
  double last_time = 0.0;
  std::optional<mid360::Scan> latest;  // for visualize

  static Instance create(const mjModel * m, int instance)
  {
    const int sensor = sensor_of(m, instance);
    if (m->sensor_cutoff[sensor] > 0) {
      throw std::invalid_argument("the sensor's cutoff must be 0: it would clip the scan index, the times and the geom ids");
    }
    mid360::LidarParams p;
    p.site = m->sensor_objid[sensor];
    p.points_per_scan = integer(m, instance, "points_per_scan", p.points_per_scan);
    if (p.points_per_scan > kMaxPoints) {
      throw std::invalid_argument("attribute points_per_scan must be at most " + std::to_string(kMaxPoints));
    }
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
    if (exclude == "true") {
      p.exclude_body = m->site_bodyid[p.site];
      if (p.exclude_body == 0) {
        throw std::invalid_argument("attribute exclude_parent_body: the site is on the world body, and excluding it "
                                    "would hide every world geom");
      }
    }
    if (p.tree == mid360::TreeUse::On) {
      const int g = mid360::StaticBvh::first_unsupported(m, p.exclude_body);
      if (g >= 0) {
        const char * name = mj_id2name(m, mjOBJ_GEOM, g);
        throw std::invalid_argument("attribute tree is on, but static geom " +
                                    std::string(name ? name : "id " + std::to_string(g)) +
                                    " is neither a box nor a plane (use auto or off)");
      }
    }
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

  // The latest completed scan into the sensor's data, or (nullptr) the empty layout.
  void write(const mjModel * m, mjData * d, const mid360::Scan * scan) const
  {
    mjtNum * out = d->sensordata + m->sensor_adr[sensor];
    const int capacity = (m->sensor_dim[sensor] - 4) / 5;
    if (!scan) {
      out[0] = -1.0;
      out[1] = out[2] = out[3] = 0.0;
      for (int i = 0; i < capacity; ++i) {
        mjtNum * point = out + 4 + 5 * i;
        point[0] = point[1] = point[2] = point[3] = 0.0;
        point[4] = -1.0;
      }
      return;
    }
    const int n = std::min(capacity, static_cast<int>(scan->points.size()));
    out[0] = scan->scan;
    out[1] = scan->t_start;
    out[2] = scan->t_end;
    out[3] = n;
    for (int i = 0; i < capacity; ++i) {
      mjtNum * point = out + 4 + 5 * i;
      if (i < n) {
        point[0] = scan->points[i].x();
        point[1] = scan->points[i].y();
        point[2] = scan->points[i].z();
        point[3] = scan->dt[i];
        point[4] = scan->geom[i];
      } else {
        point[0] = point[1] = point[2] = point[3] = 0.0;
        point[4] = -1.0;
      }
    }
  }

  void compute(const mjModel * m, mjData * d)
  {
    const double t = d->time;
    // the first compute, a reset, time going backwards or jumping past a scan period: a new run from now, the old
    // run's data gone (one scan must not mix rays from both sides of a gap)
    const double step = m->opt.timestep;
    const double gap = std::max(1.0 / lidar.params().rate_hz, step) + 0.5 * step;  // one rounded step is no jump
    const bool jump = attached && t - last_time > gap;
    if (jump && !jump_warned) {
      mju_warning("%s: time jumped forward %g s, more than a scan period: a new run (compute the sensor at least once "
                  "per scan period)",
                  kName, t - last_time);
      jump_warned = true;
    }
    if (!attached || t < last_time || jump) {
      lidar.attach(m, d, seed, t);
      attached = true;
      warned = false;
      last_time = t;
      latest.reset();
      write(m, d, nullptr);
      return;
    }
    if (t == last_time) return;  // mj_forward again at the same time: nothing is due
    lidar.advance(m, d, t);
    last_time = t;
    while (auto scan = lidar.take_scan()) {
      write(m, d, &*scan);
      latest = std::move(*scan);
    }
  }

  // Up to visualize_points of the latest scan as spheres, and at most half the scene's free geoms: MuJoCo draws the
  // plugins' geoms before the model's.
  void visualize(const mjvOption * opt, mjvScene * scn) const
  {
    if (!latest || visualize_points == 0 || !(opt->flags[mjVIS_RANGEFINDER])) return;
    const auto & scan = *latest;
    const size_t n = scan.points.size();
    const size_t budget = std::min<size_t>(visualize_points, std::max(0, scn->maxgeom - scn->ngeom) / 2);
    if (budget == 0 || n == 0) return;
    const size_t stride = (n + budget - 1) / budget;
    const float rgba[4] = {0.15f, 0.85f, 1.0f, 1.0f};
    const mjtNum size[3] = {0.022, 0.0, 0.0};
    for (const auto & batch : scan.batches) {
      for (int i = batch.first_point; i < batch.first_point + batch.points; ++i) {
        if (i % stride != 0) continue;
        if (scn->ngeom >= scn->maxgeom) return;
        const Eigen::Vector3d world = batch.sensor_position + batch.sensor_rotation * scan.points[i].cast<double>();
        mjvGeom * geom = scn->geoms + scn->ngeom;
        std::memset(geom, 0, sizeof(mjvGeom));
        mjv_initGeom(geom, mjGEOM_SPHERE, size, world.data(), nullptr, rgba);
        geom->objtype = mjOBJ_UNKNOWN;
        geom->objid = sensor;
        geom->category = mjCAT_DECOR;
        geom->segid = scn->ngeom++;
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
      const int points = integer(m, instance, "points_per_scan", mid360::LidarParams{}.points_per_scan);
      return points >= 1 && points <= kMaxPoints ? 4 + 5 * points : 4 + 5;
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
    if (dest == src) return;
    Instance * copy = nullptr;
    try {
      copy = new Instance(*of(src, instance));
    } catch (const std::exception & error) {
      mju_error("%s: copying the lidar failed: %s", kName, error.what());
      return;
    }
    delete of(dest, instance);
    dest->plugin_data[instance] = reinterpret_cast<uintptr_t>(copy);
  };
  plugin.reset = +[](const mjModel *, mjtNum *, void * plugin_data, int) {
    auto * instance = reinterpret_cast<Instance *>(plugin_data);
    instance->attached = false;
    instance->warned = false;
    instance->latest.reset();
  };
  plugin.compute = +[](const mjModel * m, mjData * d, int instance, int) {
    Instance * lidar = of(d, instance);
    try {
      lidar->compute(m, d);
    } catch (const std::exception & error) {
      if (!lidar->warned) mju_warning("%s: %s", kName, error.what());
      lidar->warned = true;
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
