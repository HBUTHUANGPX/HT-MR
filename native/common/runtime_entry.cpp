#include <cstdio>
#include <exception>

#include "common/runtime_library.hpp"

// Run after C++ initialization, before any production CLI reads bundled data.
extern "C" int __real_main(int, char**, char**);
extern "C" int __wrap_main(int argc, char** argv, char** envp) {
  try {
    htmr::runtime::verify_prefix("resource/");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "Runtime resource verification failed: %s\n", e.what());
    return 1;
  }
  return __real_main(argc, argv, envp);
}
