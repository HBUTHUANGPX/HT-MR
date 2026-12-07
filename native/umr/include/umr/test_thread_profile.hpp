#pragma once
#include <ATen/Parallel.h>
#include <cstdlib>
#include <stdexcept>
#include <string>
namespace umr::test {
inline void require_ambient16(const char* test_name = "test") {
  at::set_num_threads(16);
  if (at::get_num_threads() != 16)
    throw std::runtime_error(std::string(test_name) + ": ATen thread profile is not 16");
  if (const char* v = std::getenv("OMP_NUM_THREADS"); v && std::string(v) != "16")
    throw std::runtime_error(std::string(test_name) + ": OMP_NUM_THREADS must be 16");
  if (const char* v = std::getenv("MKL_NUM_THREADS"); v && std::string(v) != "16")
    throw std::runtime_error(std::string(test_name) + ": MKL_NUM_THREADS must be 16");
  if (const char* v = std::getenv("OPENBLAS_NUM_THREADS"); v && std::string(v) != "16")
    throw std::runtime_error(std::string(test_name) + ": OPENBLAS_NUM_THREADS must be 16");
}
}
