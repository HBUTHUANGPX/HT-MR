#include "umr/normal_backend.hpp"
namespace umr {
namespace { thread_local NormalJacobianBackend *current = nullptr; }
NormalJacobianBackend *normal_jacobian_backend() { return current; }
NormalBackendScope::NormalBackendScope(NormalJacobianBackend *backend)
    : previous_(current) { current = backend; }
NormalBackendScope::~NormalBackendScope() { current = previous_; }
}
