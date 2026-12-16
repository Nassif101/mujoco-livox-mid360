# MuJoCo 4.2.0 as the imported target mujoco::mujoco: an existing target (a parent project's), MUJOCO_ROOT (an install
# prefix with include/mujoco/ and lib/), or on Linux the release tarball for this host, downloaded and checked against
# the release's published SHA256.
set(MUJOCO_VERSION 4.2.0)
set(MUJOCO_ROOT "" CACHE PATH "A MuJoCo ${MUJOCO_VERSION} install prefix (empty: download the release on Linux)")

function(mid360_find_mujoco)
  if(TARGET mujoco::mujoco)
    return()
  endif()
  set(root "${MUJOCO_ROOT}")
  if(NOT root)
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
      message(FATAL_ERROR "Set MUJOCO_ROOT to a MuJoCo ${MUJOCO_VERSION} install prefix (include/mujoco/, lib/): "
                          "the automatic download covers Linux only")
    endif()
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
      set(arch aarch64)
      set(sha256 0c4d33b02f9089bfa3b935b5801e53fedd5907aed27a776e8ace91b0f8c18db8)
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
      set(arch x86_64)
      set(sha256 dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152)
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
    set(root ${mujoco_release_SOURCE_DIR})
  endif()
  # not cached: a changed MUJOCO_ROOT takes effect on the next configure
  find_path(include_dir mujoco/mujoco.h PATHS ${root}/include NO_DEFAULT_PATH NO_CACHE REQUIRED)
  find_library(library NAMES mujoco PATHS ${root}/lib NO_DEFAULT_PATH NO_CACHE REQUIRED)
  file(STRINGS ${include_dir}/mujoco/mujoco.h version_line REGEX "^#define mjVERSION_HEADER")
  string(REGEX MATCH "[0-9]+" header_version "${version_line}")
  if(header_version LESS 4002000)  # MAJOR * 1000000 + MINOR * 1000 + PATCH
    message(WARNING "MuJoCo at ${root} reports mjVERSION_HEADER ${header_version}; this project targets ${MUJOCO_VERSION}")
  endif()
  add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
  set_target_properties(mujoco::mujoco PROPERTIES IMPORTED_LOCATION ${library} INTERFACE_INCLUDE_DIRECTORIES ${include_dir})
  message(STATUS "MuJoCo: ${library} (mjVERSION_HEADER ${header_version})")
endfunction()

mid360_find_mujoco()
