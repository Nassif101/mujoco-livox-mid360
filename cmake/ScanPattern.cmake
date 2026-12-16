# The Livox Mid-360 scan pattern (MIT, Livox) as UnitySensors ships it, at a pinned commit: downloaded and checked at
# configure time (never committed), converted to a compact binary at build time, and installed with its license.
set(SCAN_PATTERN_COMMIT 91698e3593abdb04baac022a670cc52fee027238)
set(SCAN_PATTERN_URL
  https://raw.githubusercontent.com/Field-Robotics-Japan/UnitySensors/${SCAN_PATTERN_COMMIT}/Packages/UnitySensors/Runtime/RawData/LivoxScanPattern)
set(MID360_PATTERN_CSV ${CMAKE_CURRENT_BINARY_DIR}/mid360.csv)
set(MID360_PATTERN_LICENSE ${CMAKE_CURRENT_BINARY_DIR}/LICENSE.livox_scan_pattern)
set(MID360_PATTERN_BIN ${CMAKE_CURRENT_BINARY_DIR}/mid360.bin)
foreach(item "mid360.csv;${MID360_PATTERN_CSV};ed5f7fb5dcfa6a753ff9a58a687d90fb72af64026443fe655e7cb84e341c26a7"
             "LICENSE;${MID360_PATTERN_LICENSE};96cc49491aed23ba9035db9c074efd6a8fb19f930979ee0d8bd926b886dfb336")
  list(GET item 0 name)
  list(GET item 1 path)
  list(GET item 2 hash)
  # with EXPECTED_HASH an existing file with the right hash is kept, a wrong or partial one is fetched again
  file(DOWNLOAD ${SCAN_PATTERN_URL}/${name} ${path} EXPECTED_HASH SHA256=${hash} STATUS status)
  list(GET status 0 code)
  if(NOT code EQUAL 0)
    file(REMOVE ${path})
    message(FATAL_ERROR "Downloading the scan pattern's ${name} failed: ${status}")
  endif()
endforeach()
