// Host-side queue/lifetime regression. Link this file with src/gpu_coordinator.cpp
// instead of src/gpu_batch.cpp to inject lane initialization failures without CUDA.
#include "umr/gpu_coordinator.hpp"
#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
std::atomic<int> constructed{0}, live{0}, active{0}, peak_active{0}, fail_at{0};
std::atomic<int> unsupported_submissions{0};
void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}
} // namespace

namespace umr {
struct GpuBatchContext::Impl {
  std::vector<double> output;
  std::thread::id owner = std::this_thread::get_id();
};
GpuBatchContext::GpuBatchContext(const std::filesystem::path &, int)
    : impl_(std::make_unique<Impl>()) {
  if (++constructed == fail_at) throw std::runtime_error("injected initialization failure");
  ++live;
}
GpuBatchContext::~GpuBatchContext() { --live; }

GpuBatchContext::Completion GpuBatchContext::submit_normal_jacobian(
    GpuNormalJacobianBatch batch, GpuNormalJacobianArithmetic) {
  require(impl_->owner == std::this_thread::get_id(), "CUDA state crossed service threads");
  for (const auto &problem : batch.problems) {
    if (problem.nv < 2) {
      ++unsupported_submissions;
      throw std::runtime_error("unsupported width reached the simulated GPU batch");
    }
  }
  impl_->output.assign(batch.rotation_jacobians.begin(), batch.rotation_jacobians.end());
  const int count = ++active;
  int previous = peak_active.load();
  while (previous < count && !peak_active.compare_exchange_weak(previous, count)) {}
  return Completion(0, 0);
}

std::vector<double> GpuBatchContext::wait(Completion) {
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  --active;
  return std::move(impl_->output);
}
} // namespace umr

int main() try {
  for (int failure : {1, 2, 4}) {
    constructed = 0;
    fail_at = failure;
    bool failed = false;
    try {
      umr::GpuNormalCoordinator partial("", 2, 25, 0, 4);
    } catch (const std::runtime_error &) {
      failed = true;
    }
    require(failed && live == 0, "partial constructor leaked a service lane");
  }
  fail_at = 0;
  {
    // Release valid and invalid callers together. An invalid width must fail
    // before enqueueing, without poisoning concurrent valid requests or counts.
    umr::GpuNormalCoordinator coordinator("", 4, 5000, 0, 1);
    std::promise<void> release;
    auto start = release.get_future().share();
    std::vector<std::future<bool>> callers;
    for (size_t width : {1, 2, 3, 4}) {
      callers.push_back(std::async(std::launch::async, [&, width, start] {
        start.wait();
        std::vector<double> input(3 * width, 100 + width);
        try {
          auto output = coordinator.compute(std::vector<double>(3), input, width);
          return width >= 2 && output == input;
        } catch (const std::invalid_argument &) {
          return width == 1;
        } catch (...) {
          return false;
        }
      }));
    }
    release.set_value();
    for (auto &caller : callers)
      require(caller.get(), "invalid width poisoned a concurrent valid request");
    const auto stats = coordinator.stats();
    require(unsupported_submissions == 0 && stats.requests == 3 && stats.slots == 3 &&
                stats.per_stream_requests.at(0) == 3,
            "invalid width reached the backend or changed successful work counts");
  }
  for (unsigned delay : {0, 10, 1000}) {
    umr::GpuNormalCoordinator coordinator("", 4, delay, 0, 4);
    std::vector<std::future<void>> consumers;
    for (int task = 0; task < 24; ++task) {
      consumers.push_back(std::async(std::launch::async, [&, task] {
        for (int frame = 0; frame < 12; ++frame) {
          const size_t slots = 1 + frame % 3;
          // Echo identifies the owning request even when widths and order differ.
          const size_t width = 2 + task % 4;
          std::vector<double> input(3 * width * slots, task * 100 + frame);
          auto output = coordinator.compute(std::vector<double>(3 * slots), input, width);
          require(output == input, "GPU result delivered to the wrong request");
        }
      }));
    }
    for (auto &consumer : consumers) consumer.get();
    auto stats = coordinator.stats();
    size_t requests = 0, batches = 0;
    for (size_t count : stats.per_stream_requests) {
      require(count > 0, "idle service lane");
      requests += count;
    }
    for (size_t count : stats.per_stream_batches) batches += count;
    require(stats.requests == 288 && requests == stats.requests &&
                stats.slots == 576 && stats.batches == batches,
            "request or batch counters lost or duplicated work");
  }
  require(live == 0 && active == 0 && peak_active >= 2, "invalid simulated lane lifetime");
  std::cout << "Passed initialization recovery, mixed-width rejection and 867 tagged host requests. Peak simulated submissions: "
            << peak_active << '\n';
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
