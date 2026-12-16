# mujoco-livox-mid360

A Livox Mid-360 lidar as a MuJoCo sensor plugin. It uses Livox's real non-repetitive scan pattern, returns the same hits
as MuJoCo's ray casting, adds seeded per-point noise and dropouts, and labels every point with the geom it hit.

![The Mid-360 scan in MuJoCo's simulate: a warehouse with shelves, a pillar, a ramp and a crate sliding on a spring, the
lidar's points drawn in cyan](docs/scan.png)

## What it simulates

- **The scan pattern.** The Mid-360 does not spin through fixed rings. It traces a non-repetitive pattern that covers
  its field of view (360° around, about −7° to 52° in elevation) more densely the longer it looks. The plugin uses
  Livox's own pattern of 800000 directions. Each scan takes the next window of `points_per_scan` directions (20000 by
  default, at 10 Hz), so consecutive scans cover different directions, as on the real sensor.
- **Timing.** In `sweep` mode (the default), every physics step casts the rays due since the last step from the sensor's
  pose at that step. A moving sensor's scan therefore shows the motion distortion a real Mid-360 shows. In `instant`
  mode, the whole scan is cast at once when it is due.
- **Hits.** Rays go through MuJoCo's ray casting, so every geom type MuJoCo can cast against (including meshes and
  height fields) can be hit. Every visible geom can be hit, in every group; geoms with alpha 0 are skipped, as `mj_ray`
  skips them. When all static geoms (bodies welded to the world) are boxes and planes, a bounding volume hierarchy casts
  against them. It reproduces MuJoCo's box and plane tests operation for operation: it returns the same geom as
  `mj_ray`, at the same distance to within 1e-9 m. MuJoCo's own casting handles the moving geoms.
- **Noise and dropouts.** Gaussian range noise (`sigma`) and a share of returns dropped at random (`dropout`). Each ray's
  noise and dropout depend only on `seed`, the scan index and the ray's index in its scan, so they do not change with
  the step size or with how the scan is sliced.
- **Range.** A return counts when its range lies strictly inside (`min_range`, `max_range`) both before and after noise.
- **Labels.** Each point carries the id of the geom it hit, as ground truth for segmentation or perception tests.

## Build

Linux (x86-64 or aarch64), CMake 3.24 or newer, GCC 11 or newer (or another C++17 compiler with floating-point
`std::from_chars`), and Eigen 3.3 or newer. On Ubuntu 24.04:

```bash
sudo apt-get install -y cmake g++ libeigen3-dev libgtest-dev nlohmann-json3-dev
cmake -S . -B build
cmake --build build -j
ctest --test-dir build
```

The tests need nlohmann-json and GoogleTest (downloaded if it is missing); `-DMID360_BUILD_TESTS=OFF` skips them.

Configuring downloads the MuJoCo 4.2.0 release for the host and checks its hash. To use your own MuJoCo 4.2.0, pass
`-DMUJOCO_ROOT=<prefix>` (a directory holding `include/mujoco/` and `lib/`); on other systems this is required, and
only Linux is tested. Configuring also downloads Livox's scan pattern (see [Credits](#credits)), and building converts
it to `build/mid360.bin`. The pattern is not part of this repository.

The plugin works only with the MuJoCo version it was built against: load it into MuJoCo 4.2.0.

`cmake --install build --prefix <prefix>` installs the plugin to `<prefix>/<libdir>/libmujoco_livox_mid360.so` (`lib`,
`lib64` or a multiarch directory, as the system's convention is), the pattern to
`<prefix>/share/mujoco_livox_mid360/`, and the headers to `<prefix>/include/mid360/`.

## Use

Load the plugin, then declare the sensor on a site:

```xml
<mujoco>
  <extension>
    <plugin plugin="mujoco_livox_mid360.lidar"/>
  </extension>
  <worldbody>
    <body name="mast">
      <geom type="cylinder" pos="0 0 0.45" size="0.05 0.45"/>
      <site name="lidar" pos="0 0 1"/>
    </body>
  </worldbody>
  <sensor>
    <plugin name="mid360" plugin="mujoco_livox_mid360.lidar" objtype="site" objname="lidar">
      <config key="exclude_parent_body" value="true"/>
    </plugin>
  </sensor>
</mujoco>
```

The site's frame is the sensor's: x forward, y left, z up. An application loads the plugin with
`mj_loadPluginLibrary("<path>/libmujoco_livox_mid360.so")` before it loads the model. The `simulate` program of the
MuJoCo 4.2.0 release loads every library in its `bin/mujoco_plugin/` directory: copy `libmujoco_livox_mid360.so` and
`mid360.bin` there, then open [examples/warehouse.xml](examples/warehouse.xml).

### Attributes

| Key | Default | Meaning |
| --- | --- | --- |
| `pattern` | see below | The pattern file (`mid360.bin`, or Livox's CSV). A relative path is read from the working directory. |
| `points_per_scan` | 20000 | Directions per scan, at most 800000. |
| `rate` | 10 | Scans per second. |
| `min_range`, `max_range` | 0.1, 70 | The range a return must lie strictly inside, in meters. |
| `sigma` | 0.02 | Standard deviation of the range noise, in meters. |
| `dropout` | 0 | The share of returns dropped at random, in [0, 1). |
| `seed` | 0 | The seed of the noise and dropouts: an integer from 0 to 2147483647. |
| `mode` | `sweep` | `sweep` or `instant` (see [What it simulates](#what-it-simulates)). |
| `tree` | `auto` | The static-geometry tree: `auto` uses it when every static geom is a box or a plane, `on` requires it, `off` uses MuJoCo's casting alone. |
| `exclude_parent_body` | `false` | Whether the rays pass through the geoms of the site's body (the sensor's housing or mount). |
| `visualize_points` | 2000 | Up to this many points of the latest scan are drawn as spheres while the rangefinder visualization flag is on, and at most half the scene's free geoms; 0 draws none. |

Without `pattern`, the plugin looks for `mid360.bin` next to its library, then in `../share/mujoco_livox_mid360/` from
there, then in the install prefix chosen when configuring, then in the build directory. A bad attribute, a missing
pattern, or settings that cannot work (for example `tree="on"` with a static sphere) make the model fail to load with a
message naming the cause.

### Sensor data

The sensor's data has `4 + 5 × points_per_scan` numbers and holds the latest completed scan:

| Index | Value |
| --- | --- |
| 0 | scan index (0, 1, …; −1 before the run's first scan) |
| 1, 2 | the scan's start and end time, in seconds |
| 3 | `n`, the number of points |
| 4 + 5i … 8 + 5i | point i: x, y, z in the site's frame at the point's cast time, its time offset from the scan's start, and the geom id |

Unused slots hold zeros with geom −1. Rays without a return leave no point, so `n` is usually below `points_per_scan`.

A run starts at the first `mj_forward` or `mj_step`, after a reset, when time goes backwards, and when it jumps forwards
by more than a scan period (or the timestep, if that is longer) plus half a timestep; the first such jump warns. Until the run's first scan completes, the header is
−1, 0, 0, 0 and every slot is unused. Right after `mj_makeData` or `mj_resetData`, before the first computation, the
data is all zeros. The lidar keeps no MuJoCo state, so `mj_getState` and `mj_setState` do not save or restore it;
setting the state to another time starts a new run.

In Python, [examples/scan.py](examples/scan.py) turns the data into an `N × 3` array:

```bash
pip install mujoco==4.2.0 numpy
python3 examples/scan.py build/libmujoco_livox_mid360.so examples/warehouse.xml
```

## C++ library

The plugin wraps the library `mid360` (headers in [include/mid360/](include/mid360/)). A CMake project can add this
repository with `add_subdirectory` or `FetchContent` and link the target `mid360`; the tests and install rules then
stay off, and the variable `MID360_PATTERN_FILE` holds the path of the built `mid360.bin` (build the target
`mid360_scan_pattern` first). Set `CMAKE_BUILD_TYPE` (for example `Release`) in the parent project: without one, the
library is built unoptimized. [test/consumer/](test/consumer/) is such a project:

```cpp
#include "mid360/lidar.hpp"
#include "mid360/pattern.hpp"

mid360::LidarParams params;
params.site = mj_name2id(m, mjOBJ_SITE, "lidar");
params.exclude_body = m->site_bodyid[params.site];
mid360::Lidar lidar(params, mid360::load_pattern("build/mid360.bin"));

mj_forward(m, d);
lidar.attach(m, d, /*seed=*/7, d->time);
while (d->time < 1.0) {
  mj_step1(m, d);                // kinematics at d->time
  lidar.advance(m, d, d->time);  // casts the rays due by now
  mj_step2(m, d);
  while (auto scan = lidar.take_scan()) {
    // scan->points (sensor frame), scan->dt, scan->ray, scan->geom, and scan->batches: the time and sensor pose of
    // each slice of rays, to place the points in the world
  }
}
```

`take_scan` returns completed scans in order, so a caller that reads less often than the scan rate loses none.

## Speed

`mid360_benchmark` times the casting of whole scans through the tree plus MuJoCo, and through MuJoCo alone:

```bash
build/mid360_benchmark --model test/data/scene.xml --site lidar --pattern build/mid360.bin --slices 50 \
  --at 0,0,1.2 --at 2,2,1.5
```

`--slices 50` casts each scan in 50 calls, as sweep mode does at 10 Hz with a 2 ms step; `--slices 1` is instant mode.
`--at` moves the site's body, which must be a mocap body. Measured on a warehouse model of 605 static boxes without a
robot (not part of this repository), 20000 points per scan, 50 scans at each of five positions, one run each, on one
Apple M4 core in a Linux container:

| MuJoCo | Mode | Tree + MuJoCo | MuJoCo alone | Speed-up |
| --- | --- | --- | --- | --- |
| 4.2.0 | sweep | 3.9 ms | 5.8 ms | 1.51× |
| 4.2.0 | instant | 4.0 ms | 5.5 ms | 1.38× |

These are mean times per scan. Moving geoms (a robot) add the same cost to both columns, so the speed-up is smaller in
a scene with many of them. The tree pays off with many static geoms: on the 8 static geoms of `test/data/scene.xml` it is
slower than MuJoCo alone (0.8×), and `tree="off"` is the better choice for such small scenes.

## Limits

- No intensity or reflectivity, one return per ray, and no beam divergence.
- Noise is Gaussian in range only; directions are exact.
- Rays hit geoms only, not flexes or skins, and every geom group counts (there is no group filter).
- In sweep mode the sensor's pose is taken once per step, not interpolated within it, and a scan ends at the first
  step at or after its period: with a step that does not divide the period, scans last up to one step longer.
- The plugin must be computed at least once per scan period (`mj_step` does this); a longer gap starts a new run.
- With `tree="auto"` or `"on"`, the tree holds the static geoms as they were when the run started: after moving or
  resizing a static geom, reset the data (or use `tree="off"`).
- Two lidars with the same `seed` draw the same noise per ray, and every `mjData` of a model draws the same noise: give
  each lidar its own seed.
- The automatic MuJoCo download covers Linux only.

## Similar projects

- [MuJoCo-LiDAR](https://github.com/discoverse-dev/MuJoCo-LiDAR): lidar simulation for MuJoCo with CPU, Warp, Taichi
  and JAX backends, several sensor types and ROS integration.
- [OmniPerception](https://github.com/aCodeDog/OmniPerception): GPU lidar sensors, including Livox patterns, for
  several simulators.

This plugin differs in running inside MuJoCo as a native sensor: its data is part of `mjData`, steps with the model,
and shows in `simulate`.

## Credits

- The Mid-360 scan pattern is Livox's (MIT License, Copyright (c) 2021 livox), as published in
  [UnitySensors](https://github.com/Field-Robotics-Japan/UnitySensors). The build downloads it at a pinned commit,
  checks its hash, and installs its license next to it.
- The tree's ray-box and ray-plane tests port MuJoCo's `engine_ray.c` (Copyright 2021 DeepMind Technologies Limited,
  Apache-2.0); see [src/static_bvh.cpp](src/static_bvh.cpp).

## License

Apache-2.0; see [LICENSE](LICENSE).
