#pragma once
#include "umr/normal_backend.hpp"
#include "umr/gpu_batch.hpp"
#include <memory>
namespace umr {
struct GpuCoordinatorStats {
  size_t requests = 0, batches = 0, slots = 0, max_requests_per_batch = 0;
  std::vector<size_t> per_stream_requests, per_stream_batches;
};
class GpuNormalCoordinator final : public NormalJacobianBackend {
  struct Impl;
  std::unique_ptr<Impl> impl_;
public:
  GpuNormalCoordinator(const std::filesystem::path &cubin, size_t max_requests,
                       unsigned wait_microseconds = 100, int device = 0,
                       size_t streams = 1);
  ~GpuNormalCoordinator();
  std::vector<double> compute(const std::vector<double>&,
                             const std::vector<double>&, size_t nv) override;
  GpuCoordinatorStats stats() const;
};
}
