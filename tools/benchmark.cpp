// mid360_benchmark --model FILE --site NAME --pattern FILE [--scans N] [--points N] [--at X,Y,Z ...]
//
// The cost of casting the lidar's scans: N scans of the pattern's consecutive windows from the site (moved to each
// --at position when its body is a mocap body), cast through the static tree plus MuJoCo for the rest, and through
// MuJoCo's casting alone. Prints the mean and p99 milliseconds per scan for each.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include "mid360/cast.hpp"
#include "mid360/pattern.hpp"
#include "mid360/static_bvh.hpp"

namespace
{
int usage()
{
  std::cerr << "usage: mid360_benchmark --model FILE --site NAME --pattern FILE [--scans N] [--points N] [--at X,Y,Z ...]\n";
  return 2;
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
}  // namespace

int main(int argc, char ** argv)
{
  std::string model_path, site_name, pattern_path;
  int scans = 50, points = 20000;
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
      scans = std::stoi(argv[++i]);
    } else if (arg == "--points" && more) {
      points = std::stoi(argv[++i]);
    } else if (arg == "--at" && more) {
      std::array<double, 3> p{};
      char comma;
      std::istringstream in(argv[++i]);
      if (!(in >> p[0] >> comma >> p[1] >> comma >> p[2])) return usage();
      positions.push_back(p);
    } else {
      return usage();
    }
  }
  if (model_path.empty() || site_name.empty() || pattern_path.empty() || scans < 1 || points < 1) return usage();

  char error[1000] = "";
  mjModel * m = mj_loadXML(model_path.c_str(), nullptr, error, sizeof error);
  if (!m) {
    std::cerr << error << "\n";
    return 1;
  }
  mjData * d = mj_makeData(m);
  const int site = mj_name2id(m, mjOBJ_SITE, site_name.c_str());
  const auto pattern = mid360::load_pattern(pattern_path);
  if (site < 0 || points > static_cast<int>(pattern.directions.size())) {
    std::cerr << "unknown site " << site_name << " or too many points\n";
    return 1;
  }
  const int mocap = m->body_mocapid[m->site_bodyid[site]];
  if (!positions.empty() && mocap < 0) {
    std::cerr << "--at needs the site on a mocap body\n";
    return 1;
  }
  if (positions.empty()) positions.push_back({0.0, 0.0, 0.0});

  std::vector<double> tree_ms, mujoco_ms;
  const bool supported = mid360::StaticBvh::supports(m);
  std::vector<mjtNum> vec(3 * static_cast<size_t>(points)), dist(points);
  std::vector<int> geom(points);
  for (const auto & p : positions) {
    if (mocap >= 0 && !(p[0] == 0.0 && p[1] == 0.0 && p[2] == 0.0 && positions.size() == 1)) {
      for (int i = 0; i < 3; ++i) d->mocap_pos[3 * mocap + i] = p[i];
    }
    mj_forward(m, d);
    const std::unique_ptr<mid360::StaticBvh> tree = supported ? std::make_unique<mid360::StaticBvh>(m, d) : nullptr;
    const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> R(d->site_xmat + 9 * site);
    const long size = static_cast<long>(pattern.directions.size());
    for (int s = 0; s < scans; ++s) {
      for (int k = 0; k < points; ++k) {
        const Eigen::Vector3d dir = R * pattern.directions[(static_cast<long>(s) * points + k) % size];
        for (int i = 0; i < 3; ++i) vec[3 * k + i] = dir(i);
      }
      for (const bool use_tree : {true, false}) {
        if (use_tree && !tree) continue;
        const auto start = std::chrono::steady_clock::now();
        mid360::cast_rays(m, d, d->site_xpos + 3 * site, vec.data(), points, use_tree ? tree.get() : nullptr, 70.0, -1,
                          geom.data(), dist.data());
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        (use_tree ? tree_ms : mujoco_ms).push_back(ms);
      }
    }
  }
  std::printf("MuJoCo %s, %s, %d positions x %d scans x %d points\n", mj_versionString(), model_path.c_str(),
              static_cast<int>(positions.size()), scans, points);
  if (tree_ms.empty()) {
    std::printf("tree: unsupported (static geoms other than boxes and planes)\n");
  } else {
    const auto t = stats(tree_ms);
    std::printf("tree + MuJoCo: mean %.2f ms, p99 %.2f ms per scan\n", t.mean_ms, t.p99_ms);
  }
  const auto u = stats(mujoco_ms);
  std::printf("MuJoCo alone:  mean %.2f ms, p99 %.2f ms per scan\n", u.mean_ms, u.p99_ms);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
