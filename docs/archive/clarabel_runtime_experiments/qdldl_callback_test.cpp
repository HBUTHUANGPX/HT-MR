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
} // namespace

int main(int argc, char **argv) try {
  if (argc != 2)
    throw std::runtime_error("Usage: qdldl_callback_test kernel.cubin");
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
  if (!stats.requests || stats.max_batch < 2)
    throw std::runtime_error("No concurrent QDLDL callback batching observed");
  std::cout << "Exact requests=" << stats.requests << " batches=" << stats.batches
            << " max_batch=" << stats.max_batch << '\n';
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
