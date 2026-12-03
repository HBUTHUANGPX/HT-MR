#pragma once

#include "qdldl_callback.h"

#include <cstddef>
#include <memory>

namespace umr {

struct QdldlCoordinatorStats {
  std::size_t requests = 0;
  std::size_t batches = 0;
  std::size_t max_batch = 0;
  uint64_t factor_cache_hits = 0;
};

class QdldlCoordinator {
public:
  QdldlCoordinator(const char *cubin, std::size_t batch_limit,
                   unsigned wait_microseconds);
  ~QdldlCoordinator();
  QdldlCoordinator(const QdldlCoordinator &) = delete;
  QdldlCoordinator &operator=(const QdldlCoordinator &) = delete;

  QdldlCoordinatorStats stats() const;
  static int solve(void *userdata, uint64_t generation, size_t n, const size_t *columns,
                   const size_t *rows, const double *values,
                   const size_t *permutation, const double *inverse_diagonal,
                   const double *rhs, double *output) noexcept;

private:
  struct State;
  std::unique_ptr<State> state_;
};

// Install once per worker thread for the duration of its solver requests.
class QdldlCallbackScope {
public:
  explicit QdldlCallbackScope(QdldlCoordinator &coordinator) {
    umr_solver_set_qdldl_callback_v3(QdldlCoordinator::solve, &coordinator);
  }
  ~QdldlCallbackScope() { umr_solver_set_qdldl_callback_v3(nullptr, nullptr); }
  QdldlCallbackScope(const QdldlCallbackScope &) = delete;
  QdldlCallbackScope &operator=(const QdldlCallbackScope &) = delete;
};

} // namespace umr
