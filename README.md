# mujoco-livox-mid360

A Livox Mid-360 lidar as a MuJoCo sensor plugin. It uses Livox's real non-repetitive scan pattern, returns the same hits
as MuJoCo's ray casting, adds seeded per-point noise and dropouts, and labels every point with the geom it hit.

![The Mid-360 scan in MuJoCo's simulate: a warehouse with shelves, pillars, a ramp and a swinging crate, the lidar's
points drawn in cyan](docs/scan.png)

## What it simulates

- **The scan pattern.** The Mid-360 does not spin through fixed rings. It traces a non-repetitive pattern that covers
  its field of view (360° around, about −7° to 52° in elevation) more densely the longer it looks. The plugin uses
  Livox's own pattern of 800000 directions. Each scan takes the next window of `points_per_scan` directions (20000 by
  default, at 10 Hz), so consecutive scans cover different directions, as on the real sensor.
- **Timing.** In `sweep` mode (the default), every physics step casts the rays due since the last step from the sensor's
  pose at that step. A moving sensor's scan therefore shows the motion distortion a real Mid-360 shows. In `instant`
  mode, the whole scan is cast at once when it is due.
- **Hits.** Rays go through MuJoCo's ray casting, so every geom type MuJoCo can cast against (including meshes and
  height fields) is seen. Every visible geom counts, in every group; geoms with alpha 0 are skipped, as `mj_ray` skips
  them. When all static geoms (bodies welded to the world) are boxes and planes, a bounding volume hierarchy answers for
  them. It reproduces MuJoCo's box and plane tests operation for operation: it returns the same geom as `mj_ray`, at the
  same distance to within 1e-9 m. MuJoCo's own casting handles the moving geoms.
- **Noise and dropouts.** Gaussian range noise (`sigma`) and a share of returns dropped at random (`dropout`). Both are
  drawn per ray from a counter-based generator seeded by `seed`, the scan index and the ray index: the same seed gives
  the same scans, independent of the step size or of how the scan is sliced.
- **Range.** A return counts when its range lies strictly inside (`min_range`, `max_range`) both before and after noise.
- **Labels.** Each point carries the id of the geom it hit, as ground truth for segmentation or perception tests.

## Build

Linux (x86-64 or aarch64), CMake 3.24 or newer, a C++17 compiler, and Eigen 3.3 or newer:

```bash
sudo apt-get install -y cmake g++ libeigen3-dev libgtest-dev nlohmann-json3-dev   # the last two for the tests
cmake -S . -B build
cmake --build build -j
ctest --test-dir build
```

Configuring downloads the MuJoCo 4.1.0 release for the host and checks its hash. To use your own MuJoCo 4.1.0, pass
`-DMUJOCO_ROOT=<prefix>` (a directory holding `include/mujoco/` and `lib/`); on other systems this is required, and
only Linux is tested. Configuring also downloads Livox's scan pattern (see [Credits](#credits)) and converts it to
`build/mid360.bin`. The pattern is not part of this repository.

`cmake --install build --prefix <prefix>` installs the plugin to `<prefix>/lib/libmujoco_livox_mid360.so` and the
pattern to `<prefix>/share/mujoco_livox_mid360/`.

## Use

Load the plugin, then declare the sensor on a site:

```xml
<mujoco>
  <extension>
    <plugin plugin="mujoco_livox_mid360.lidar"/>
  </extension>
  <worldbody>
    <body name="mast">
      <geom type="cylinder" pos="0 0 0.7" size="0.05 0.7"/>
      <site name="lidar" pos="0 0 1.5"/>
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
`mj_loadPluginLibrary("<path>/libmujoco_livox_mid360.so")` before it loads the model. MuJoCo's `simulate` loads every
library in its `bin/mujoco_plugin/` directory: copy `libmujoco_livox_mid360.so` and `mid360.bin` there, then open
[examples/warehouse.xml](examples/warehouse.xml).

### Attributes

| Key | Default | Meaning |
| --- | --- | --- |
| `pattern` | see below | The pattern file (`mid360.bin`, or Livox's CSV). A relative path is read from the working directory. |
| `points_per_scan` | 20000 | Directions per scan, at most 800000. |
| `rate` | 10 | Scans per second. |
| `min_range`, `max_range` | 0.1, 70 | The range a return must lie strictly inside, in meters. |
| `sigma` | 0.02 | Standard deviation of the range noise, in meters. |
| `dropout` | 0 | The share of returns dropped at random, in [0, 1). |
| `seed` | 0 | The seed of the noise and dropouts. |
| `mode` | `sweep` | `sweep` or `instant` (see [What it simulates](#what-it-simulates)). |
| `tree` | `auto` | The static-geometry tree: `auto` uses it when every static geom is a box or a plane, `on` requires it, `off` uses MuJoCo's casting alone. |
| `exclude_parent_body` | `false` | Whether the rays pass through the geoms of the site's body (the sensor's housing or mount). |
| `visualize_points` | 2000 | Points of the latest scan drawn as spheres while the rangefinder visualization flag is on; 0 draws none. |

Without `pattern`, the plugin looks for `mid360.bin` next to its library, then in `../share/mujoco_livox_mid360/` from
there, then in the install and build directories. A bad attribute, a missing pattern, or settings that cannot work (for
example `tree="on"` with a static sphere) make the model fail to load with a message naming the cause.

### Sensor data

The sensor's data has `4 + 5 × points_per_scan` numbers and holds the latest completed scan:

| Index | Value |
| --- | --- |
| 0 | scan index (0, 1, …) |
| 1, 2 | the scan's start and end time, in seconds |
| 3 | `n`, the number of points |
| 4 + 5i … 8 + 5i | point i: x, y, z in the site's frame at the point's cast time, its time offset from the scan's start, and the geom id |

Unused slots hold zeros with geom −1. Rays without a return leave no point, so `n` is usually below `points_per_scan`.
A run starts at the first computation, after a reset, and whenever time goes backwards; until its first scan
completes, the data is empty. The lidar keeps no MuJoCo state, so `mj_getState` and `mj_setState` do not save or
restore it.

In Python (the `mujoco` package, 4.1.0), [examples/scan.py](examples/scan.py) turns the data into an `N × 3` array:

```bash
python3 examples/scan.py build/libmujoco_livox_mid360.so examples/warehouse.xml
```

## C++ library

The plugin wraps the library `mid360` (headers in [include/mid360/](include/mid360/)). It can be used directly with
`add_subdirectory` or `FetchContent` and the target `mid360`:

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
build/mid360_benchmark --model scene.xml --site lidar --pattern build/mid360.bin --slices 50 --at 0,0,1.5 --at 5,5,1.5
```

`--slices 50` casts each scan in 50 calls, as sweep mode does at 10 Hz with a 2 ms step; `--slices 1` is instant mode.
On a warehouse model of 605 static boxes without a robot (20000 points per scan, 50 scans at each of five positions,
one Apple M4 core in a Linux container):

| MuJoCo | Mode | Tree + MuJoCo | MuJoCo alone | Speed-up |
| --- | --- | --- | --- | --- |
| 4.1.0 | sweep | 10.8 ms | 21.5 ms | 1.98× |
| 4.1.0 | instant | 10.8 ms | 17.1 ms | 1.58× |
| main (unreleased, Dec 2026) | sweep | 4.3 ms | 6.4 ms | 1.48× |
| main (unreleased, Dec 2026) | instant | 4.2 ms | 5.8 ms | 1.37× |

These are mean times per scan. MuJoCo's unreleased main branch casts rays much faster, and the tree still helps there.
Moving geoms (a robot) add the same cost to both columns, so the speed-up is smaller in a scene with many of them.

## Limits

- No intensity or reflectivity, one return per ray, and no beam divergence.
- Noise is Gaussian in range only; directions are exact.
- In sweep mode the sensor's pose is taken once per step, not interpolated within it, and a scan ends at the first
  step at or after its period: with a step that does not divide the period, scans last up to one step longer.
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
