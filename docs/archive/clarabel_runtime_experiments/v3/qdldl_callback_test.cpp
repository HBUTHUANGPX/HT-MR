#include "qdldl_coordinator.hpp"

#include <array>
#include <barrier>
#include <bit>
#include <cstdint>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct CscView {
  std::size_t rows, cols, nnz;
  const std::size_t *columns, *indices;
  const double *values;
};
struct ConeView {
  std::uint32_t kind;
  std::size_t dim;
  double parameter;
};
struct SolutionView {
  std::size_t n, m;
  const double *x, *s, *z;
  const char *status;
  std::uint32_t iterations;
  double objective, dual_objective, primal_residual, dual_residual;
};
extern "C" int umr_solver_create(const CscView *, const double *, const CscView *,
                                const double *, const ConeView *, std::size_t,
                                const std::uint8_t *, std::size_t, void **, char *,
                                std::size_t);
extern "C" int umr_solver_solve(void *, SolutionView *, char *, std::size_t);
extern "C" void umr_solver_destroy(void *);

struct Snapshot {
  std::string status;
  std::uint32_t iterations;
  std::vector<std::uint64_t> result;
  bool operator==(const Snapshot &) const = default;
};

Snapshot solve(double scale) {
  const std::size_t p_columns[]{0, 1, 2}, p_rows[]{0, 1};
  const double p_values[]{1., 2.}, q[]{-scale, -scale * 1.5};
  const std::size_t a_columns[]{0, 2, 4}, a_rows[]{0, 2, 1, 3};
  const double a_values[]{-1., 1., -1., 1.}, b[]{0., 0., 2., 2.};
  const CscView p{2, 2, 2, p_columns, p_rows, p_values};
  const CscView a{4, 2, 4, a_columns, a_rows, a_values};
  const ConeView cone{1, 4, 0.};
  const std::string settings = R"({"verbose":false,"direct_solve_method":"qdldl"})";
  char error[512]{};
  void *handle = nullptr;
  if (umr_solver_create(&p, q, &a, b, &cone, 1,
      reinterpret_cast<const std::uint8_t *>(settings.data()), settings.size(),
      &handle, error, sizeof(error)))
    throw std::runtime_error(error);

  const std::unique_ptr<void, void (*)(void *)> owner(handle, umr_solver_destroy);
  SolutionView view{};
  if (umr_solver_solve(handle, &view, error, sizeof(error)))
    throw std::runtime_error(error);
  Snapshot output{view.status, view.iterations, {}};
  auto add = [&](const double *values, std::size_t count) {
    for (std::size_t i = 0; i < count; ++i)
      output.result.push_back(std::bit_cast<std::uint64_t>(values[i]));
  };
  add(view.x, view.n);
  add(view.s, view.m);
  add(view.z, view.m);
  const double scalars[]{view.objective, view.dual_objective, view.primal_residual,
                         view.dual_residual};
  add(scalars, 4);
  return output;
}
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
} // namespace

int main(int argc, char **argv) try {
  if (argc != 2)
    throw std::runtime_error("Usage: qdldl_callback_test kernel.cubin");
  check_factor_cache(argv[1]);
  constexpr std::array<double, 4> scales{.15, .6, 1.7, 2.9};
  std::array<Snapshot, scales.size()> expected;
  for (std::size_t i = 0; i < scales.size(); ++i)
    expected[i] = solve(scales[i]);
  umr::QdldlCoordinator gpu(argv[1], scales.size(), 20'000);
  std::barrier ready(static_cast<std::ptrdiff_t>(scales.size()));
  std::vector<std::future<Snapshot>> tasks;
  for (double scale : scales) {
    tasks.push_back(std::async(std::launch::async, [&, scale] {
      umr::QdldlCallbackScope callback(gpu);
      ready.arrive_and_wait();
      return solve(scale);
    }));
  }
  for (std::size_t i = 0; i < scales.size(); ++i)
    if (tasks[i].get() != expected[i] || expected[i].status != "Solved")
      throw std::runtime_error("GPU callback QP result differs from CPU oracle");
  const auto stats = gpu.stats();
  if (!stats.requests || stats.max_batch < 2 || !stats.factor_cache_hits)
    throw std::runtime_error("No concurrent QDLDL callback batching observed");
  std::cout << "Exact requests=" << stats.requests << " batches=" << stats.batches
            << " max_batch=" << stats.max_batch
            << " factor_cache_hits=" << stats.factor_cache_hits << '\n';
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
