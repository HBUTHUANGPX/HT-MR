#include "umr/lafan.hpp"
#include "umr/test_thread_profile.hpp"
#include <iostream>
int main(int argc, char **argv) try {
  if (argc != 5)
    return 2;
  umr::test::require_ambient16(__FILE__);
  umr::convert_lafan(argv[1], argv[2], argv[3], argv[4]);
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
