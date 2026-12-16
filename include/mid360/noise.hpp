#pragma once
// Seeded draws for the lidar: pure functions of (seed, scan, point index), so every point of every scan gets an
// independent draw and a run repeats exactly. They follow Unity.Mathematics' hash and Random: a linear hash of the
// three integers, Wang's hash, and a xorshift32 generator.
#include <cstdint>

namespace mid360
{
// Gaussian range noise with standard deviation `sigma` (Box-Muller on the hashed state).
float range_noise(uint32_t seed, uint32_t scan, int index, float sigma);
// A uniform [0, 1) draw for the same (seed, scan, index), independent of the noise (a salted seed): the dropouts.
float uniform(uint32_t seed, uint32_t scan, int index);
}  // namespace mid360
