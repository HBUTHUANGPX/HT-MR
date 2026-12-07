#include "umr/aten_runtime.hpp"
#include <cstdio>
#include <cstdlib>
#include <exception>

namespace {
// Delivered as a link-line object, not an unreferenced static archive member.
// DSO constructors (including Torch) finish first; run before application C++
// globals can create workers. Explicit loader calls remain available for dlopen.
#if defined(__GNUC__) && defined(__linux__)
__attribute__((constructor(101)))
#endif
void initialize_before_workers() {
  try {
    umr::initialize_aten_runtime();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ATen startup failed: %s\n", e.what());
    std::abort();
  }
}
#if !defined(__GNUC__) || !defined(__linux__)
const bool initialized = (initialize_before_workers(), true);
#endif
}
