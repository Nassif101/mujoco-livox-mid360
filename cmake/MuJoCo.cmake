# MuJoCo 4.1.0 as the imported target mujoco::mujoco: from MUJOCO_ROOT (an extracted release), or the Linux release
# tarball for this host, downloaded and checked against the release's published SHA256.
set(MUJOCO_VERSION 4.1.0)
set(MUJOCO_ROOT "" CACHE PATH "An extracted MuJoCo ${MUJOCO_VERSION} release (empty: download it on Linux)")

if(NOT MUJOCO_ROOT)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "Set MUJOCO_ROOT to a MuJoCo ${MUJOCO_VERSION} release: the download covers Linux only")
  endif()
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(arch aarch64)
    set(sha256 622b605b48805efc24ddc536d5e4bddcd555840290823f96e0ae5070c213b2af)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    set(arch x86_64)
    set(sha256 37ccefc17bbd880239337c1a51622140b19287769130acb619ceccf921eae8a7)
  else()
    message(FATAL_ERROR "No MuJoCo ${MUJOCO_VERSION} release for ${CMAKE_SYSTEM_PROCESSOR}: set MUJOCO_ROOT")
  endif()
  include(FetchContent)
  FetchContent_Declare(mujoco_release
    URL https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-${arch}.tar.gz
    URL_HASH SHA256=${sha256}
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR no-cmake-project)  # populate only: the release is not a CMake project
  FetchContent_MakeAvailable(mujoco_release)
  set(MUJOCO_ROOT ${mujoco_release_SOURCE_DIR})
endif()

find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h PATHS ${MUJOCO_ROOT}/include NO_DEFAULT_PATH REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco PATHS ${MUJOCO_ROOT}/lib NO_DEFAULT_PATH REQUIRED)
add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION ${MUJOCO_LIBRARY}
  INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_INCLUDE_DIR})
message(STATUS "MuJoCo: ${MUJOCO_LIBRARY}")
