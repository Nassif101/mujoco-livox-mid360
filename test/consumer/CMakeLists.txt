# A project that uses the library through add_subdirectory, as the README describes: no tests or install rules of
# mujoco-livox-mid360 come along, and MID360_PATTERN_FILE names the built pattern.
#   cmake -S test/consumer -B consumer-build -DMID360_SOURCE_DIR=<this repository>
cmake_minimum_required(VERSION 3.24)
project(mid360_consumer LANGUAGES CXX)
add_subdirectory(${MID360_SOURCE_DIR} mid360)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE mid360)
target_compile_definitions(consumer PRIVATE PATTERN="${MID360_PATTERN_FILE}"
  SCENE="${MID360_SOURCE_DIR}/test/data/scene.xml")
add_dependencies(consumer mid360_scan_pattern)
