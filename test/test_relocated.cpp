// The plugin moved away from its build tree (installed under another prefix, or copied into simulate's plugin
// directory) finds its pattern next to itself first, then in ../share/mujoco_livox_mid360/ from there. Its own test
// program: a process loads one copy of the plugin.
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

namespace
{
const std::string kDir = MID360_RELOCATED_DIR;

// A binary pattern of `count` level directions.
void write_pattern(const std::string & path, uint32_t count)
{
  std::filesystem::create_directories(std::filesystem::path(path).parent_path());
  std::ofstream out(path, std::ios::binary);
  out.write("M360SCN1", 8);
  out.write(reinterpret_cast<const char *>(&count), sizeof count);
  for (uint32_t i = 0; i < count; ++i) {
    const float angles[2] = {360.0f * static_cast<float>(i) / static_cast<float>(count), 90.0f};
    out.write(reinterpret_cast<const char *>(angles), sizeof angles);
  }
}

// The compile error of a model with a lidar of `points` points per scan and no pattern attribute, or "".
std::string compile_error(int points)
{
  const std::string xml = R"(<mujoco><extension><plugin plugin="mujoco_livox_mid360.lidar"/></extension>
    <worldbody><geom type="plane" size="0 0 0.05"/><site name="lidar" pos="0 0 1"/></worldbody>
    <sensor><plugin name="mid360" plugin="mujoco_livox_mid360.lidar" objtype="site" objname="lidar">
      <config key="points_per_scan" value=")" +
                          std::to_string(points) + R"("/></plugin></sensor></mujoco>)";
  char error[1000] = "";
  mjSpec * spec = mj_parseXMLString(xml.c_str(), nullptr, error, sizeof error);
  mjModel * m = spec ? mj_compile(spec, nullptr) : nullptr;
  const std::string what = m ? "" : spec ? mjs_getError(spec) : error;
  mj_deleteModel(m);
  mj_deleteSpec(spec);
  return what;
}
}  // namespace

TEST(Relocated, FindsThePatternNextToItselfFirst)
{
  std::filesystem::remove(kDir + "/lib/mid360.bin");
  write_pattern(kDir + "/share/mujoco_livox_mid360/mid360.bin", 5);
  mj_loadPluginLibrary((kDir + "/lib/" MID360_PLUGIN_NAME).c_str());
  EXPECT_EQ(compile_error(5), "");
  auto what = compile_error(6);
  EXPECT_NE(what.find("pattern's 5 directions"), std::string::npos) << what;
  write_pattern(kDir + "/lib/mid360.bin", 4);
  what = compile_error(5);
  EXPECT_NE(what.find("pattern's 4 directions"), std::string::npos) << what;
}
