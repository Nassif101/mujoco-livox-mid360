#include "mid360/pattern.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace mid360
{
namespace
{
constexpr char kMagic[8] = {'M', '3', '6', '0', 'S', 'C', 'N', '1'};

// Azimuth and zenith (degrees, float) per direction, interleaved.
std::vector<float> read_csv(const std::string & path)
{
  std::ifstream in(path);
  std::string line;
  if (!in || !std::getline(in, line)) throw std::runtime_error("Cannot read the scan pattern " + path);
  int azimuth = -1, zenith = -1, column = 0;
  std::stringstream header(line);
  for (std::string name; std::getline(header, name, ','); ++column) {
    for (auto & ch : name) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    if (name.find("zenith") != std::string::npos) zenith = column;
    else if (name.find("azimuth") != std::string::npos) azimuth = column;
  }
  if (azimuth < 0 || zenith < 0) throw std::runtime_error("No Azimuth and Zenith columns in " + path);
  std::vector<float> data;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    std::stringstream row(line);
    std::vector<std::string> cells;
    for (std::string cell; std::getline(row, cell, ',');) cells.push_back(cell);
    if (static_cast<int>(cells.size()) <= std::max(azimuth, zenith)) {
      throw std::runtime_error("A short row in the scan pattern " + path + ": " + line);
    }
    float values[2];
    for (int i = 0; i < 2; ++i) {
      const std::string & cell = cells[i == 0 ? azimuth : zenith];
      const char * first = cell.data();
      const char * last = cell.data() + cell.size();
      while (first < last && std::isspace(static_cast<unsigned char>(*first))) ++first;
      while (last > first && std::isspace(static_cast<unsigned char>(last[-1]))) --last;
      // locale-independent, the whole cell, finite: "12abc", "nan" or an empty cell is malformed
      const auto [end, ec] = std::from_chars(first, last, values[i]);
      if (ec != std::errc() || end != last || first == last || !std::isfinite(values[i])) {
        throw std::runtime_error("A malformed row in the scan pattern " + path + ": " + line);
      }
    }
    data.push_back(values[0]);
    data.push_back(values[1]);
  }
  return data;
}

std::vector<float> read_binary(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  char magic[8];
  uint32_t count = 0;
  if (!in.read(magic, 8) || std::memcmp(magic, kMagic, 8) != 0 ||
      !in.read(reinterpret_cast<char *>(&count), sizeof count)) {
    throw std::runtime_error("Not a scan pattern: " + path);
  }
  // the size must match the count exactly: a corrupt count must not drive the allocation
  in.seekg(0, std::ios::end);
  const auto size = static_cast<unsigned long long>(in.tellg());
  if (size != 12ull + 8ull * count) {
    throw std::runtime_error("A corrupt scan pattern (" + std::to_string(count) + " directions announced, " +
                             std::to_string(size) + " bytes): " + path);
  }
  in.seekg(12);
  std::vector<float> data(2 * static_cast<size_t>(count));
  if (!in.read(reinterpret_cast<char *>(data.data()), static_cast<std::streamsize>(data.size() * sizeof(float)))) {
    throw std::runtime_error("A truncated scan pattern: " + path);
  }
  for (const float angle : data) {
    if (!std::isfinite(angle)) throw std::runtime_error("A scan pattern with an angle that is not a finite number: " + path);
  }
  return data;
}

bool is_binary(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot read the scan pattern " + path);
  char magic[8] = {};
  in.read(magic, 8);
  return std::memcmp(magic, kMagic, 8) == 0;
}
}  // namespace

ScanPattern load_pattern(const std::string & path)
{
  const auto data = is_binary(path) ? read_binary(path) : read_csv(path);
  ScanPattern p;
  p.directions.reserve(data.size() / 2);
  constexpr double deg = M_PI / 180.0;
  for (size_t i = 0; i + 1 < data.size(); i += 2) {
    const double a = data[i] * deg, z = data[i + 1] * deg;
    p.directions.emplace_back(std::sin(z) * std::cos(a), -std::sin(z) * std::sin(a), std::cos(z));
  }
  if (p.directions.empty()) throw std::runtime_error("An empty scan pattern: " + path);
  return p;
}

void convert_pattern(const std::string & csv_path, const std::string & binary_path)
{
  const auto data = read_csv(csv_path);
  if (data.empty()) throw std::runtime_error("No directions in the scan pattern " + csv_path);
  std::ofstream out(binary_path, std::ios::binary);
  const uint32_t count = static_cast<uint32_t>(data.size() / 2);
  out.write(kMagic, 8);
  out.write(reinterpret_cast<const char *>(&count), sizeof count);
  out.write(reinterpret_cast<const char *>(data.data()), static_cast<std::streamsize>(data.size() * sizeof(float)));
  if (!out) throw std::runtime_error("Cannot write " + binary_path);
}
}  // namespace mid360
