// mid360_benchmark --model FILE --site NAME --pattern FILE [--scans N] [--points N] [--slices N] [--at X,Y,Z ...]
//
// The cost of casting the lidar's scans: N scans of the pattern's consecutive windows from the site (its mocap body
// moved to each --at position), cast through the static tree plus MuJoCo for the rest, and through MuJoCo's casting
// alone. --slices casts each scan in that many consecutive calls, as sweep mode does once per physics step (50 at 10 Hz
// and a 2 ms step); 1 is instant mode. Prints the mean and p99 milliseconds per scan for each, per position and over
// all of them.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <exception>
#include <iostream>
#include <memory>
#include <numeric>
#include <string>
#include <system_error>
#include <vector>

#include "mid360/cast.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace
{
int usage()
{
  std::cerr << "usage: mid360_benchmark --model FILE --site NAME --pattern FILE [--scans N] [--points N] [--slices N] "
               "[--at X,Y,Z ...]\n";
  return 2;
}

// The whole of `text` as a number, or false.
template <typename T>
bool parse(const std::string & text, T & value)
{
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  return error == std::errc() && end == text.data() + text.size();
}

bool parse_position(const std::string & text, std::array<double, 3> & p)
{
  const auto first = text.find(','), second = first == std::string::npos ? first : text.find(',', first + 1);
  if (second == std::string::npos) return false;
  return parse(text.substr(0, first), p[0]) && parse(text.substr(first + 1, second - first - 1), p[1]) &&
         parse(text.substr(second + 1), p[2]);
}

struct Stats
{
  double mean_ms, p99_ms;
};

Stats stats(std::vector<double> ms)
{
  std::sort(ms.begin(), ms.end());
  const double mean = std::accumulate(ms.begin(), ms.end(), 0.0) / ms.size();
  return {mean, ms[std::min(ms.size() - 1, static_cast<size_t>(0.99 * ms.size()))]};
}

void print(const char * label, const std::vector<double> & tree_ms, const std::vector<double> & mujoco_ms)
{
  const auto u = stats(mujoco_ms);
  if (tree_ms.empty()) {
    std::printf("%s MuJoCo alone: mean %.2f ms, p99 %.2f ms per scan\n", label, u.mean_ms, u.p99_ms);
    return;
  }
  const auto t = stats(tree_ms);
  std::printf("%s tree + MuJoCo: mean %.2f ms, p99 %.2f ms; MuJoCo alone: mean %.2f ms, p99 %.2f ms per scan "
              "(%.2fx)\n",
              label, t.mean_ms, t.p99_ms, u.mean_ms, u.p99_ms, u.mean_ms / t.mean_ms);
}

int run(int argc, char ** argv)
{
  std::string model_path, site_name, pattern_path;
  int scans = 50, points = 20000, slices = 1;
  std::vector<std::array<double, 3>> positions;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const bool more = i + 1 < argc;
    if (arg == "--model" && more) {
      model_path = argv[++i];
    } else if (arg == "--site" && more) {
      site_name = argv[++i];
    } else if (arg == "--pattern" && more) {
      pattern_path = argv[++i];
    } else if (arg == "--scans" && more) {
      if (!parse(argv[++i], scans)) return usage();
    } else if (arg == "--points" && more) {
      if (!parse(argv[++i], points)) return usage();
    } else if (arg == "--slices" && more) {
      if (!parse(argv[++i], slices)) return usage();
    } else if (arg == "--at" && more) {
      std::array<double, 3> p{};
      if (!parse_position(argv[++i], p)) return usage();
      positions.push_back(p);
    } else {
      return usage();
    }
  }
  if (model_path.empty() || site_name.empty() || pattern_path.empty() || scans < 1 || points < 1 || slices < 1 ||
      slices > points) {
    return usage();
  }

  char error[1000] = "";
  mjModel * m = mj_loadXML(model_path.c_str(), nullptr, error, sizeof error);
  if (!m) {
    std::cerr << error << "\n";
    return 1;
  }
  mjData * d = mj_makeData(m);
  const auto cleanup = [&] {
    mj_deleteData(d);
    mj_deleteModel(m);
  };
  const int site = mj_name2id(m, mjOBJ_SITE, site_name.c_str());
  const auto pattern = mid360::load_pattern(pattern_path);
  if (site < 0 || points > static_cast<int>(pattern.directions.size())) {
    std::cerr << "unknown site " << site_name << " or more points than the pattern's "
              << pattern.directions.size() << "\n";
    cleanup();
    return 1;
  }
  // a mocap body is a weld root: a site on a body welded to it moves with it
  const int mocap = m->body_mocapid[m->body_weldid[m->site_bodyid[site]]];
  const bool moved = !positions.empty();
  if (moved && mocap < 0) {
    std::cerr << "--at needs the site on a mocap body (or a body welded to one)\n";
    cleanup();
    return 1;
  }
  if (!moved) positions.push_back({});

  int static_geoms = 0;
  for (int g = 0; g < m->ngeom; ++g) static_geoms += m->body_weldid[m->geom_bodyid[g]] == 0;
  const bool supported = mid360::StaticBvh::supports(m);
  std::printf("MuJoCo %s, %s: %d geoms (%d static), %d positions x %d scans x %d points in %d slice%s\n",
              mj_versionString(), model_path.c_str(), static_cast<int>(m->ngeom), static_geoms, static_cast<int>(positions.size()),
              scans, points, slices, slices == 1 ? "" : "s");
  if (!supported) std::printf("tree: unsupported (static geoms other than boxes and planes)\n");

  std::vector<double> tree_all, mujoco_all;
  std::vector<mjtNum> vec(3 * static_cast<size_t>(points)), dist(points);
  std::vector<int> geom(points);
  const long size = static_cast<long>(pattern.directions.size());
  for (const auto & p : positions) {
    if (moved) {
      for (int i = 0; i < 3; ++i) d->mocap_pos[3 * mocap + i] = p[i];
    }
    mj_forward(m, d);
    std::unique_ptr<mid360::StaticBvh> tree;
    if (supported) {
      const auto start = std::chrono::steady_clock::now();
      tree = std::make_unique<mid360::StaticBvh>(m, d);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
      std::printf("site at %.2f %.2f %.2f: tree of %d geoms built in %.2f ms\n", d->site_xpos[3 * site],
                  d->site_xpos[3 * site + 1], d->site_xpos[3 * site + 2], tree->geoms(), ms);
    }
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(d->site_xmat + 9 * site);
    const auto cast_scan = [&](const mid360::StaticBvh * with) {
      for (int s = 0; s < slices; ++s) {  // slice s: rays [s * points / slices, (s + 1) * points / slices)
        const int first = static_cast<int>(static_cast<long>(s) * points / slices);
        const int last = static_cast<int>(static_cast<long>(s + 1) * points / slices);
        mid360::cast_rays(m, d, d->site_xpos + 3 * site, vec.data() + 3 * first, last - first, with, 70.0, -1,
                          geom.data() + first, dist.data() + first);
      }
    };
    std::vector<double> tree_ms, mujoco_ms;
    for (int s = 0; s < scans; ++s) {
      for (int k = 0; k < points; ++k) {
        const Eigen::Vector3d dir = R * pattern.directions[(static_cast<long>(s) * points + k) % size];
        for (int i = 0; i < 3; ++i) vec[3 * k + i] = dir(i);
      }
      for (const bool use_tree : {true, false}) {
        if (use_tree && !tree) continue;
        if (s == 0) cast_scan(use_tree ? tree.get() : nullptr);  // warm-up, untimed
        const auto start = std::chrono::steady_clock::now();
        cast_scan(use_tree ? tree.get() : nullptr);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        (use_tree ? tree_ms : mujoco_ms).push_back(ms);
      }
    }
    if (positions.size() > 1) print("  here:", tree_ms, mujoco_ms);
    tree_all.insert(tree_all.end(), tree_ms.begin(), tree_ms.end());
    mujoco_all.insert(mujoco_all.end(), mujoco_ms.begin(), mujoco_ms.end());
  }
  print("all:", tree_all, mujoco_all);
  cleanup();
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & error) {
    std::cerr << "mid360_benchmark: " << error.what() << "\n";
    return 1;
  }
}
