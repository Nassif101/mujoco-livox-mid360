#pragma once
// The Livox Mid-360's non-repetitive scan pattern: 800000 ray directions in the order the sensor sweeps them.
#include <string>
#include <vector>

#include <Eigen/Core>

namespace mid360
{
// Directions in the sensor frame (x forward, y left, z up), unit length, in the pattern's order.
struct ScanPattern
{
  std::vector<Eigen::Vector3d> directions;
};

// Reads the compact binary ("M360SCN1", uint32 count, count x float32 azimuth and zenith in degrees) or Livox's CSV
// (a header naming the Azimuth and Zenith columns, then one row per direction). Angles go through float either way:
// direction = (sin z cos a, -sin z sin a, cos z). Throws std::runtime_error naming the path.
ScanPattern load_pattern(const std::string & path);

// Converts Livox's CSV to the compact binary. Throws std::runtime_error naming the path.
void convert_pattern(const std::string & csv_path, const std::string & binary_path);
}  // namespace mid360
