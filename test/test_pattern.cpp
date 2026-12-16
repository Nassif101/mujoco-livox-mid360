#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "mid360/pattern.hpp"

namespace
{
const mid360::ScanPattern & pattern()
{
  static const auto p = mid360::load_pattern(MID360_PATTERN_BIN);
  return p;
}

// A file of this test process in the temp directory, removed when the test binary exits.
std::string temp_file(const std::string & name, const std::string & content)
{
  static std::vector<std::filesystem::path> made;
  static const struct Cleanup
  {
    ~Cleanup()
    {
      for (const auto & path : made) std::filesystem::remove(path);
    }
  } cleanup;
  const auto path = std::filesystem::temp_directory_path() / ("mid360_" + std::to_string(::getpid()) + "_" + name);
  std::ofstream(path, std::ios::binary) << content;
  made.push_back(path);
  return path.string();
}

std::string binary(uint32_t count, size_t data_bytes)
{
  std::string bytes = "M360SCN1";
  bytes.append(reinterpret_cast<const char *>(&count), 4);
  bytes.append(data_bytes, '\0');
  return bytes;
}

// One direction whose azimuth is NaN.
std::string nan_binary()
{
  std::string bytes = binary(1, 0);
  const float angles[2] = {std::numeric_limits<float>::quiet_NaN(), 90.0f};
  bytes.append(reinterpret_cast<const char *>(angles), sizeof angles);
  return bytes;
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
  for (const auto & [name, content] : std::vector<std::pair<std::string, std::string>>{
         {"short.bin", "M360SCN1\x01\x00"},               // magic and half a count
         {"truncated.bin", binary(100, 8)},                // 100 directions announced, one present
         {"huge_count.bin", binary(0xFFFFFFFFu, 16)},      // a corrupt count: no 34 GB allocation
         {"trailing.bin", binary(1, 8 + 4)},               // bytes after the announced directions
         {"empty.bin", binary(0, 0)},
         {"nan.bin", nan_binary()},                        // one direction, its azimuth not a number
         {"garbage.csv", "0123456789"}}) {
    const auto path = temp_file(name, content);
    const auto what = what_of(path);
    EXPECT_NE(what.find(path), std::string::npos) << name << ": " << what;
  }
}

TEST(Pattern, CsvWithCrLfLoads)
{
  const auto p = mid360::load_pattern(temp_file("crlf.csv", "Time,Azimuth,Zenith\r\n1,0,90\r\n2,90,90\r\n3,0,0\r\n"));
  ASSERT_EQ(p.directions.size(), 3u);
  EXPECT_TRUE(p.directions[0].isApprox(Eigen::Vector3d(1, 0, 0), 1e-6));
  EXPECT_TRUE(p.directions[1].isApprox(Eigen::Vector3d(0, -1, 0), 1e-6));
  EXPECT_TRUE(p.directions[2].isApprox(Eigen::Vector3d(0, 0, 1), 1e-6));
}

TEST(Pattern, CsvRejectsMalformedRowsNamingThePath)
{
  for (const auto & [name, content] : std::vector<std::pair<std::string, std::string>>{
         {"short_row.csv", "Time,Azimuth,Zenith\n1,0\n"},
         {"bad_cell.csv", "Time,Azimuth,Zenith\n1,12abc,90\n"},
         {"nan_cell.csv", "Time,Azimuth,Zenith\n1,nan,90\n"},
         {"header_only.csv", "Time,Azimuth,Zenith\n"}}) {
    const auto path = temp_file(name, content);
    const auto what = what_of(path);
    EXPECT_NE(what.find(path), std::string::npos) << name << ": " << what;
  }
}

TEST(Pattern, ConvertRejectsAnEmptyCsv)
{
  const auto csv = temp_file("header_only_convert.csv", "Time,Azimuth,Zenith\n");
  const auto out = temp_file("never_written.bin", "");
  EXPECT_THROW(mid360::convert_pattern(csv, out), std::runtime_error);
}
