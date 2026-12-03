#include "qdldl_coordinator.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace umr {

struct QdldlCoordinator::State {
  struct Request {
    UmrQdldlSolveJob job;
    int result = 1;
    bool done = false;
  };

  State(const char *cubin, std::size_t max, unsigned delay)
      : maximum(max), wait(delay),
        batch(umr_gpu_qdldl_batch_create(cubin), umr_gpu_qdldl_batch_destroy) {
    if (!maximum || maximum > 64)
      throw std::invalid_argument("QDLDL coordinator batch limit must be in [1, 64]");
    if (!batch)
      throw std::runtime_error("Cannot initialize the QDLDL CUDA batch");
    requests.reserve(maximum);
    jobs.reserve(maximum);
    worker = std::thread([this] { execute(); });
  }

  ~State() {
    {
      std::lock_guard guard(mutex);
      stopping = true;
    }
    ready.notify_one();
    worker.join();
  }

  int submit(UmrQdldlSolveJob job) {
    Request request{job};
    std::unique_lock lock(mutex);
    if (stopping)
      return 1;
    queue.push_back(&request);
    ready.notify_one();
    // The originating Rust call owns its arrays and stays blocked until this
    // returns. The worker completes the stack request while holding the lock.
    completed.wait(lock, [&] { return request.done; });
    return request.result;
  }

  void execute() {
    bool failed = false;
    for (;;) {
      {
        std::unique_lock lock(mutex);
        ready.wait(lock, [&] { return stopping || !queue.empty(); });
        if (stopping && queue.empty())
          return;
        if (wait.count() && queue.size() < maximum && !failed)
          ready.wait_for(lock, wait, [&] { return stopping || queue.size() >= maximum; });
        while (!queue.empty() && requests.size() < maximum) {
          requests.push_back(queue.front());
          queue.pop_front();
        }
      }
      for (const auto &request : requests)
        jobs.push_back(request->job);
      if (!failed)
        failed = umr_gpu_qdldl_solve_batch_v3(batch.get(), jobs.data(), jobs.size()) != 0;
      {
        std::lock_guard guard(mutex);
        if (!failed) {
          counters.requests += jobs.size();
          ++counters.batches;
          counters.factor_cache_hits = umr_gpu_qdldl_cache_hits_v3(batch.get());
          counters.max_batch = std::max(counters.max_batch, jobs.size());
        }
        for (auto *request : requests) {
          request->result = failed ? 1 : 0;
          request->done = true;
        }
      }
      completed.notify_all();
      requests.clear();
      jobs.clear();
    }
  }

  const std::size_t maximum;
  const std::chrono::microseconds wait;
  std::unique_ptr<void, void (*)(void *)> batch;
  mutable std::mutex mutex;
  std::condition_variable ready, completed;
  std::deque<Request *> queue;
  std::vector<Request *> requests;
  std::vector<UmrQdldlSolveJob> jobs;
  bool stopping = false;
  QdldlCoordinatorStats counters;
  std::thread worker;
};

QdldlCoordinator::QdldlCoordinator(const char *cubin, std::size_t batch_limit,
                                   unsigned wait_microseconds)
    : state_(std::make_unique<State>(cubin, batch_limit, wait_microseconds)) {}

QdldlCoordinator::~QdldlCoordinator() = default;

QdldlCoordinatorStats QdldlCoordinator::stats() const {
  std::lock_guard guard(state_->mutex);
  return state_->counters;
}

int QdldlCoordinator::solve(void *userdata, uint64_t generation, size_t n, const size_t *columns,
                             const size_t *rows, const double *values,
                             const size_t *permutation, const double *inverse_diagonal,
                             const double *rhs, double *output) noexcept {
  if (!userdata)
    return 1;
  try {
    auto &coordinator = *static_cast<QdldlCoordinator *>(userdata);
    return coordinator.state_->submit(
        {n, columns, rows, values, permutation, inverse_diagonal, rhs, output, generation});
  } catch (...) {
    return 1;
  }
}

} // namespace umr
