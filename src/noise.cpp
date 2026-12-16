#include "mid360/noise.hpp"

#include <cmath>
#include <cstring>

namespace mid360
{
namespace
{
// A linear hash of three integers: odd multipliers and an offset.
uint32_t hash3(uint32_t a, uint32_t b, uint32_t c) { return a * 0xCD266C89u + b * 0xF1852A33u + c * 0x77E35E77u + 0x863E3729u; }

// Thomas Wang's 32-bit integer hash.
uint32_t wang_hash(uint32_t n)
{
  n = (n ^ 61u) ^ (n >> 16);
  n *= 9u;
  n = n ^ (n >> 4);
  n *= 0x27d4eb2du;
  n = n ^ (n >> 15);
  return n;
}

// Marsaglia's xorshift32 generator (shifts 13, 17, 5), advanced once when seeded; a float in [0, 1) from the state's
// top 23 bits.
struct Random
{
  uint32_t state;
  explicit Random(uint32_t seed) : state(seed) { next_state(); }
  uint32_t next_state()
  {
    const uint32_t t = state;
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return t;
  }
  float next_float()
  {
    const uint32_t bits = 0x3f800000u | (next_state() >> 9);
    float f;
    std::memcpy(&f, &bits, sizeof f);
    return f - 1.0f;
  }
};

// float log, sqrt and cos computed in double and rounded to float
float flog(float x) { return static_cast<float>(std::log(static_cast<double>(x))); }
float fsqrt(float x) { return static_cast<float>(std::sqrt(static_cast<double>(x))); }
float fcos(float x) { return static_cast<float>(std::cos(static_cast<double>(x))); }
}  // namespace

float range_noise(uint32_t seed, uint32_t scan, int index, float sigma)
{
  Random random(wang_hash(hash3(seed, scan, static_cast<uint32_t>(index)) + 62u));
  // Box-Muller; 1 - u keeps the logarithm finite
  const float u1 = 1.0f - random.next_float();
  const float u2 = random.next_float();
  const float two_pi = 2.0f * static_cast<float>(M_PI);
  return sigma * fsqrt(-2.0f * flog(u1)) * fcos(two_pi * u2);
}
float uniform(uint32_t seed, uint32_t scan, int index)
{
  Random random(wang_hash(hash3(seed ^ 0x9E3779B9u, scan, static_cast<uint32_t>(index)) + 62u));
  return random.next_float();
}
}  // namespace mid360
