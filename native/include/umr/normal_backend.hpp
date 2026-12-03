#pragma once
#include <cstddef>
#include <vector>
namespace umr {
// Optional per-worker normal Jacobian transport. The caller owns all state and
// blocks until outputs are ready; trajectory warm-start order cannot advance.
class NormalJacobianBackend {
public:
  virtual ~NormalJacobianBackend() = default;
  virtual std::vector<double> compute(const std::vector<double>& normals,
                                     const std::vector<double>& rotations,
                                     size_t nv) = 0;
};
NormalJacobianBackend *normal_jacobian_backend();
class NormalBackendScope {
  NormalJacobianBackend *previous_;
public:
  explicit NormalBackendScope(NormalJacobianBackend *);
  ~NormalBackendScope();
  NormalBackendScope(const NormalBackendScope&) = delete;
  NormalBackendScope& operator=(const NormalBackendScope&) = delete;
};
}
