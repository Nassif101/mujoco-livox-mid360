#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "mid360/pattern.hpp"

namespace
{
const mid360::ScanPattern & pattern()
{
  static const auto p = mid360::load_pattern(MID360_PATTERN_BIN);
  return p;
}

std::string temp_file(const std::string & name, const std::string & content)
{
  const auto path =
    (std::filesystem::temp_directory_path() / ("mid360_" + std::to_string(::getpid()) + "_" + name)).string();
  std::ofstream(path, std::ios::binary) << content;
  return path;
}

std::string what_of(const std::string & path)
{
  try {
    mid360::load_pattern(path);
  } catch (const std::runtime_error & error) {
    return error.what();
  }
  return "";
}
}  // namespace

TEST(Pattern, MatchesTheLivoxCsv)
{
  const auto & p = pattern();
  ASSERT_EQ(p.directions.size(), 800000u);
  // The CSV's last row (azimuth -146.931, zenith 40.061) and its first three rows, as unit vectors in the sensor frame
  // (x forward, y left, z up).
  EXPECT_NEAR(p.directions.back().x(), -0.53934836, 1e-6);
  EXPECT_NEAR(p.directions.back().y(), 0.35118103, 1e-6);
  EXPECT_NEAR(p.directions.back().z(), 0.7653597, 1e-6);
  const double first[3][3] = {{0.010812953, -0.6133357, 0.7897483},
                              {0.0114096105, -0.65365124, 0.7567098},
                              {0.012031436, -0.6892743, 0.7244005}};
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(p.directions[i].x(), first[i][0], 1e-6) << i;
    EXPECT_NEAR(p.directions[i].y(), first[i][1], 1e-6) << i;
    EXPECT_NEAR(p.directions[i].z(), first[i][2], 1e-6) << i;
  }
  for (const auto & dir : p.directions) ASSERT_NEAR(dir.norm(), 1.0, 1e-12);
}

TEST(Pattern, BinaryAndCsvAgree)
{
  const auto csv = mid360::load_pattern(MID360_PATTERN_CSV);
  ASSERT_EQ(csv.directions.size(), pattern().directions.size());
  for (size_t i = 0; i < csv.directions.size(); ++i) ASSERT_EQ(csv.directions[i], pattern().directions[i]) << i;
}

TEST(Pattern, MissingFileNamesThePath)
{
  const auto what = what_of("/no/such/pattern.bin");
  EXPECT_NE(what.find("/no/such/pattern.bin"), std::string::npos) << what;
}

TEST(Pattern, CorruptFileNamesThePath)
{
  const auto path = temp_file("corrupt.bin", "0123456789");
  const auto what = what_of(path);
  EXPECT_NE(what.find(path), std::string::npos) << what;
}
