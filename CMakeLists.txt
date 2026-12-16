cmake_minimum_required(VERSION 3.24)
project(mujoco_livox_mid360 VERSION 0.1.0 LANGUAGES CXX)

option(MID360_BUILD_TESTS "Build the tests (needs nlohmann-json; GoogleTest is downloaded if missing)"
  ${PROJECT_IS_TOP_LEVEL})
option(MID360_INSTALL "Install the plugin, the pattern and the headers" ${PROJECT_IS_TOP_LEVEL})

# Ray casting and Eigen: optimize unless the caller chose a build type (a parent project keeps its own choice).
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(GNUInstallDirs)

find_package(Eigen3 REQUIRED NO_MODULE)  # no version in the call: Eigen 5's version file would refuse "3.3"
if(Eigen3_VERSION VERSION_LESS 3.3)
  message(FATAL_ERROR "Eigen 3.3 or newer is required (found ${Eigen3_VERSION})")
endif()
include(cmake/MuJoCo.cmake)
include(cmake/ScanPattern.cmake)

# The lidar library: scan pattern, noise, ray casting.
add_library(mid360 STATIC src/pattern.cpp src/noise.cpp src/static_bvh.cpp src/cast.cpp src/lidar.cpp)
target_include_directories(mid360 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(mid360 PUBLIC Eigen3::Eigen mujoco::mujoco)
target_compile_options(mid360 PRIVATE -Wall -Wextra -Wpedantic)
# no fused multiply-adds: the tree's ray tests must round exactly as MuJoCo's ray casting does
set_source_files_properties(src/static_bvh.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
set_target_properties(mid360 PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The pattern's binary, converted at build time.
add_executable(mid360_make_scan_pattern tools/make_scan_pattern.cpp)
target_link_libraries(mid360_make_scan_pattern PRIVATE mid360)
add_custom_command(OUTPUT ${MID360_PATTERN_BIN}
  COMMAND mid360_make_scan_pattern ${MID360_PATTERN_CSV} ${MID360_PATTERN_BIN}
  DEPENDS mid360_make_scan_pattern ${MID360_PATTERN_CSV} VERBATIM)
add_custom_target(mid360_scan_pattern ALL DEPENDS ${MID360_PATTERN_BIN})
# for a parent project (add_subdirectory or FetchContent): where the built pattern lands
set(MID360_PATTERN_FILE ${MID360_PATTERN_BIN} CACHE INTERNAL "The built Mid-360 scan pattern (mid360.bin)")

set(MID360_SHARE_DIR ${CMAKE_INSTALL_DATADIR}/mujoco_livox_mid360)
# The MuJoCo sensor plugin: applications load it with mj_loadPluginLibrary (MuJoCo's simulate loads every library in
# its bin/mujoco_plugin/ directory).
add_library(mujoco_livox_mid360 SHARED src/plugin.cpp)
target_link_libraries(mujoco_livox_mid360 PRIVATE mid360)
target_compile_options(mujoco_livox_mid360 PRIVATE -Wall -Wextra -Wpedantic)
# export nothing: MuJoCo finds the plugin through its load-time registration, and a host that links mid360 itself must
# not see two copies of its symbols
set_target_properties(mujoco_livox_mid360 PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
include(CheckLinkerFlag)
check_linker_flag(CXX "LINKER:--exclude-libs,ALL" MID360_LINKER_EXCLUDE_LIBS)  # GNU-style linkers
if(MID360_LINKER_EXCLUDE_LIBS)
  target_link_options(mujoco_livox_mid360 PRIVATE "LINKER:--exclude-libs,ALL")
endif()
target_compile_definitions(mujoco_livox_mid360 PRIVATE
  MID360_INSTALLED_PATTERN="${CMAKE_INSTALL_FULL_DATADIR}/mujoco_livox_mid360/mid360.bin"
  MID360_BUILD_PATTERN="${MID360_PATTERN_BIN}")
add_dependencies(mujoco_livox_mid360 mid360_scan_pattern)

# Ray-casting cost of the static tree against MuJoCo's casting alone.
add_executable(mid360_benchmark tools/benchmark.cpp)
if(NOT PROJECT_IS_TOP_LEVEL)  # a parent project builds the plugin and the benchmark only when it asks for them
  set_target_properties(mujoco_livox_mid360 mid360_benchmark PROPERTIES EXCLUDE_FROM_ALL TRUE)
endif()
target_link_libraries(mid360_benchmark PRIVATE mid360)
target_compile_options(mid360_benchmark PRIVATE -Wall -Wextra -Wpedantic)

if(MID360_INSTALL)
  install(TARGETS mujoco_livox_mid360 LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
  install(FILES ${MID360_PATTERN_BIN} ${MID360_PATTERN_LICENSE} DESTINATION ${MID360_SHARE_DIR})
  install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()

if(MID360_BUILD_TESTS)
  include(CTest)
endif()
if(MID360_BUILD_TESTS AND BUILD_TESTING)
  find_package(GTest QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)  # never install the fetched GoogleTest with this project
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(googletest URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
      URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926 DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(googletest)
  endif()
  include(GoogleTest)
  find_package(nlohmann_json 3 REQUIRED)
  foreach(name pattern noise static_bvh cast lidar reference plugin relocated)
    add_executable(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE mid360 GTest::gtest_main nlohmann_json::nlohmann_json)
    target_compile_definitions(test_${name} PRIVATE
      MID360_PATTERN_BIN="${MID360_PATTERN_BIN}" MID360_PATTERN_CSV="${MID360_PATTERN_CSV}"
      MID360_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    add_dependencies(test_${name} mid360_scan_pattern mujoco_livox_mid360)
    target_compile_definitions(test_${name} PRIVATE MID360_PLUGIN_PATH="$<TARGET_FILE:mujoco_livox_mid360>"
      MID360_EXAMPLES="${CMAKE_CURRENT_SOURCE_DIR}/examples")
    gtest_discover_tests(test_${name} DISCOVERY_TIMEOUT 60)
  endforeach()
  # a copy of the plugin away from its build tree, for test_relocated
  set(MID360_RELOCATED_DIR ${CMAKE_CURRENT_BINARY_DIR}/relocated)
  add_custom_command(TARGET mujoco_livox_mid360 POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory ${MID360_RELOCATED_DIR}/lib
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:mujoco_livox_mid360> ${MID360_RELOCATED_DIR}/lib/)
  target_compile_definitions(test_relocated PRIVATE MID360_RELOCATED_DIR="${MID360_RELOCATED_DIR}"
    MID360_PLUGIN_NAME="$<TARGET_FILE_NAME:mujoco_livox_mid360>")
  set(bench mid360_benchmark --model ${CMAKE_CURRENT_SOURCE_DIR}/test/data/scene.xml --site lidar
    --pattern ${MID360_PATTERN_BIN} --scans 2 --points 2000)
  add_test(NAME benchmark_runs COMMAND ${bench})
  set_tests_properties(benchmark_runs PROPERTIES PASS_REGULAR_EXPRESSION "all: tree \\+ MuJoCo: mean")
  add_test(NAME benchmark_sweep_moved COMMAND ${bench} --slices 50 --at 0,0,1.2 --at 1,1,1.5)
  set_tests_properties(benchmark_sweep_moved PROPERTIES PASS_REGULAR_EXPRESSION "site at 1.00 1.00 1.50.*here: tree \\+ MuJoCo")
  add_test(NAME benchmark_rejects_bad_numbers COMMAND ${bench} --scans 5x)
  set_tests_properties(benchmark_rejects_bad_numbers PROPERTIES WILL_FAIL TRUE)
  # the plugin exports no symbols of the mid360 library
  if(MID360_LINKER_EXCLUDE_LIBS AND CMAKE_NM)
    add_test(NAME plugin_exports_no_library_symbols
      COMMAND sh -c "${CMAKE_NM} -D --defined-only -C $<TARGET_FILE:mujoco_livox_mid360> | grep -c 'mid360::' || true")
    set_tests_properties(plugin_exports_no_library_symbols PROPERTIES PASS_REGULAR_EXPRESSION "^0\n")
  endif()
endif()
