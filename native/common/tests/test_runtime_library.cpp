#include <iostream>

#include "common/runtime_library.hpp"
int main(int argc, char** argv) {
  try {
    if (argc == 1) {
      htmr::runtime::verify_all();
      return 0;
    }
    if (argc != 2) return 2;
    std::cout << htmr::runtime::library(argv[1], "HTMR_TEST_RUNTIME_OVERRIDE") << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
