#include "umr/gpu_coordinator.hpp"
#include <algorithm>
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <thread>
#include <stdexcept>
namespace umr {
struct GpuNormalCoordinator::Impl {
  struct Request {
    std::vector<double> normals, rotations;
    size_t nv;
    std::promise<std::vector<double>> result;
  };
  mutable std::mutex mutex;
  std::condition_variable ready;
  std::deque<std::shared_ptr<Request>> queue;
  bool stopping = false;
  size_t maximum;
  unsigned wait_us;
  std::vector<std::thread> threads;
  GpuCoordinatorStats counters;
  Impl(const std::filesystem::path &cubin, size_t max_requests, unsigned delay, int device, size_t streams)
      : maximum(max_requests), wait_us(delay) {
    if (!maximum) throw std::invalid_argument("GPU batch capacity must be positive");
    if (!streams || streams > 64) throw std::invalid_argument("GPU stream count must be in [1,64]");
    counters.per_stream_batches.resize(streams);
    counters.per_stream_requests.resize(streams);
    threads.reserve(streams);
    try {
    for (size_t lane = 0; lane < streams; ++lane) {
    std::promise<void> initialized;
    auto init = initialized.get_future();
    threads.emplace_back([this, cubin, device, lane, done = std::move(initialized)]() mutable {
      std::unique_ptr<GpuBatchContext> gpu;
      std::vector<std::shared_ptr<Request>> work;
      try { gpu = std::make_unique<GpuBatchContext>(cubin, device); work.reserve(maximum); done.set_value(); }
      catch (...) { done.set_exception(std::current_exception()); return; }
      for (;;) {
        work.clear();
        {
          std::unique_lock lock(mutex);
          ready.wait(lock, [&]{ return stopping || !queue.empty(); });
          if (stopping && queue.empty()) return;
          if (queue.size() < maximum && wait_us)
            ready.wait_for(lock, std::chrono::microseconds(wait_us), [&]{ return stopping || queue.size() >= maximum; });
          while (!queue.empty() && work.size() < maximum) {
            work.push_back(queue.front()); queue.pop_front();
          }
        }
        // Another stream may have consumed the queued work during the timed wait.
        if (work.empty()) continue;
        try {
          std::vector<GpuNormalJacobianProblem> problems;
          std::vector<double> normals, rotations;
          std::vector<size_t> offsets{0};
          for (const auto &request : work) {
            for (size_t i = 0; i < request->normals.size()/3; ++i)
              problems.push_back({rotations.size() + i*3*request->nv, static_cast<uint32_t>(request->nv)});
            normals.insert(normals.end(), request->normals.begin(), request->normals.end());
            rotations.insert(rotations.end(), request->rotations.begin(), request->rotations.end());
            offsets.push_back(rotations.size());
          }
          auto output = gpu->wait(gpu->submit_normal_jacobian({problems, normals, rotations}, GpuNormalJacobianArithmetic::fused));
          std::vector<std::vector<double>> slices;
          slices.reserve(work.size());
          for (size_t i = 0; i < work.size(); ++i)
            slices.emplace_back(output.begin()+offsets[i], output.begin()+offsets[i+1]);
          {
            std::lock_guard lock(mutex);
            counters.requests += work.size(); ++counters.batches;
            counters.slots += problems.size();
            ++counters.per_stream_batches[lane];
            counters.per_stream_requests[lane] += work.size();
            counters.max_requests_per_batch = std::max(counters.max_requests_per_batch, work.size());
          }
          for (size_t i = 0; i < work.size(); ++i)
            work[i]->result.set_value(std::move(slices[i]));
        } catch (...) {
          for (auto &request : work) request->result.set_exception(std::current_exception());
        }
      }
    });
    init.get();
    }
    } catch (...) {
      { std::lock_guard lock(mutex); stopping = true; }
      ready.notify_all();
      for (auto &thread : threads) thread.join();
      throw;
    }
  }
  ~Impl() {
    { std::lock_guard lock(mutex); stopping = true; }
    ready.notify_all();
    for (auto &thread : threads) thread.join();
  }
};
GpuNormalCoordinator::GpuNormalCoordinator(const std::filesystem::path &cubin, size_t count, unsigned wait, int device, size_t streams)
    : impl_(std::make_unique<Impl>(cubin, count, wait, device, streams)) {}
GpuNormalCoordinator::~GpuNormalCoordinator() = default;
std::vector<double> GpuNormalCoordinator::compute(const std::vector<double> &n, const std::vector<double> &j, size_t nv) {
  if (nv < 2 || nv > UINT32_MAX || n.size()%3 || j.size() != n.size()*nv)
    throw std::invalid_argument("GPU coordinator input shape mismatch");
  if (n.empty()) return {};
  auto request = std::make_shared<Impl::Request>();
  request->normals=n; request->rotations=j; request->nv=nv;
  auto result=request->result.get_future();
  { std::lock_guard lock(impl_->mutex); impl_->queue.push_back(request); }
  impl_->ready.notify_one();
  return result.get();
}
GpuCoordinatorStats GpuNormalCoordinator::stats() const {
  std::lock_guard lock(impl_->mutex); return impl_->counters;
}
}
