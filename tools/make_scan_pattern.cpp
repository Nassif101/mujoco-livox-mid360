// mid360_make_scan_pattern IN.csv OUT.bin: Livox's scan-pattern CSV to the compact binary the lidar loads quickly.
#include <exception>
#include <iostream>

#include "mid360/pattern.hpp"

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::cerr << "usage: mid360_make_scan_pattern IN.csv OUT.bin\n";
    return 2;
  }
  try {
    mid360::convert_pattern(argv[1], argv[2]);
  } catch (const std::exception & error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return 0;
}
