#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <vector>

namespace umr {

int visible_cuda_device_count();

struct GpuNormalJacobianProblem {
  std::size_t offset; // Offset into the packed 3 x nv rotation Jacobians.
  std::uint32_t nv;    // At least two columns (the CPU GEMM path).
};

struct GpuNormalJacobianBatch {
  std::span<const GpuNormalJacobianProblem> problems;
  std::span<const double> normals; // Three doubles per problem.
  std::span<const double> rotation_jacobians;
};

// Diagnostic variants are explicit because the CPU dispatch can vary by host.
enum class GpuNormalJacobianArithmetic : unsigned {
  ordered = 0,
  fused = 1,
  separate = 2,
  fused_first_product = 3,
};

class GpuBatchContext {
public:
  class Completion {
    friend class GpuBatchContext;
    Completion(std::uint64_t owner, std::uint64_t generation)
        : owner_(owner), generation_(generation) {}
    std::uint64_t owner_;
    std::uint64_t generation_;
  };

  explicit GpuBatchContext(const std::filesystem::path &cubin, int device = 0);
  ~GpuBatchContext();
  GpuBatchContext(const GpuBatchContext &) = delete;
  GpuBatchContext &operator=(const GpuBatchContext &) = delete;

  // Call serially from one coordinator. Inputs may be released on return.
  // One submission can be in flight. An empty submission still has a token.
  Completion submit_normal_jacobian(GpuNormalJacobianBatch batch,
                                    GpuNormalJacobianArithmetic arithmetic);
  // Consumes the token and returns packed 3 x nv output in input order.
  std::vector<double> wait(Completion completion);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace umr
