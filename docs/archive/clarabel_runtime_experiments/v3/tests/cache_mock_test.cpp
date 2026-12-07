#include "qdldl_coordinator.hpp"
#include <array>
#include <stdexcept>
#include <iostream>
#include <vector>
#include <numeric>
void check_factor_cache(const char *cubin) {
  constexpr std::size_t count = 64;
  const std::size_t columns[]{0, 0, 0}, permutation[]{1, 0};
  const double rhs[]{1.5, -2.};
  std::array<std::array<double, 2>, count> inverse{}, output{};
  std::array<UmrQdldlSolveJob, count> jobs;
  for (std::size_t i = 0; i < count; ++i) {
    inverse[i] = {double(i + 1), double(i + 3)};
    jobs[i] = {2, columns, nullptr, nullptr, permutation, inverse[i].data(),
               rhs, output[i].data(), i + 1};
  }
  const std::unique_ptr<void, decltype(&umr_gpu_qdldl_batch_destroy)> batch(
      umr_gpu_qdldl_batch_create(cubin), umr_gpu_qdldl_batch_destroy);
  if (!batch)
    throw std::runtime_error("Cannot create QDLDL cache test context");
  auto run = [&](std::size_t first, std::size_t size) {
    if (umr_gpu_qdldl_solve_batch_v3(batch.get(), jobs.data() + first, size))
      throw std::runtime_error("QDLDL cache test batch failed");
    for (std::size_t i = first; i < first + size; ++i)
      if (output[i] != std::array<double, 2>{rhs[0] * inverse[i][1],
                                              rhs[1] * inverse[i][0]})
        throw std::runtime_error("QDLDL cache replay returned stale factors");
  };
  run(0, count);       // The last 32 jobs use uncached storage in this launch.
  run(0, 2);           // Both factors are still cached from the first launch.
  run(32, 32);         // Replace the first 32 cached generations.
  run(0, 2);           // Repack the original factors after eviction.
  if (umr_gpu_qdldl_cache_hits_v3(batch.get()) != 2)
    throw std::runtime_error("QDLDL cache test did not exercise misses and hits");
}
void check_oversized() {
  constexpr size_t n = 90000;
  std::vector<size_t> col(n+1, 0), perm(n);
  std::iota(perm.begin(),perm.end(),size_t(0));
  std::vector<double> inv(n, 2.), rhs(n, 3.), out(n);
  auto *batch=umr_gpu_qdldl_batch_create("mock.cubin");
  if (!batch) throw std::runtime_error("Create oversized context");
  UmrQdldlSolveJob job{n,col.data(),nullptr,nullptr,perm.data(),inv.data(),rhs.data(),out.data(),999};
  for (int run=0;run<2;++run) {
    if (umr_gpu_qdldl_solve_batch_v3(batch,&job,1)) throw std::runtime_error("Oversized fallback failed");
    for (double x:out) if(x!=6.) throw std::runtime_error("Oversized fallback changed result");
  }
  if (umr_gpu_qdldl_cache_hits_v3(batch)) throw std::runtime_error("Oversized factor was cached");
  umr_gpu_qdldl_batch_destroy(batch);
}
int main() { check_oversized(); check_factor_cache("mock.cubin"); std::cout << "Cache eviction/order control passed in mock driver\n"; }
