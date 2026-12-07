#pragma once
#include "umr/sort.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <vector>
// NumPy 1.26.4 dispatches float argsort to its pinned AVX512_SKX kernel.
// Keep the ISA-local implementation and symbols private to this translation
// unit; the rest of source feature generation remains baseline-compatible.
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
#include <immintrin.h>
#include <cstdio>
#pragma GCC push_options
#pragma GCC target("avx512f,avx512dq,avx512vl,avx512bw,avx512cd")
namespace {
#include "source_sort_numpy126/avx512-64bit-argsort.hpp"
template <typename T>
__attribute__((noinline)) std::vector<size_t>
source_numpy126_argsort_skx(const std::vector<T> &input) {
  auto values = input;
  std::vector<int64_t> indices(values.size());
  std::iota(indices.begin(), indices.end(), 0);
  avx512_argsort(values.data(), indices.data(), values.size());
  return {indices.begin(), indices.end()};
}
}
#pragma GCC pop_options
#define HTMR_SOURCE_NUMPY126_SKX 1
#endif
namespace umr {
namespace {
template <typename T>
std::vector<size_t> source_numpy126_argsort(const std::vector<T> &values) {
#ifdef HTMR_SOURCE_NUMPY126_SKX
  if (__builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
      __builtin_cpu_supports("avx512vl") && __builtin_cpu_supports("avx512bw") &&
      __builtin_cpu_supports("avx512cd"))
    return source_numpy126_argsort_skx(values);
#endif
  return argsort(std::vector<double>(values.begin(), values.end()));
}
}
}
