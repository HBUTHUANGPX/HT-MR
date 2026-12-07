#include "umr/body_reductions.hpp"
#include "umr/aten_runtime.hpp"
#include <ATen/ATen.h>
#include <ATen/Context.h>
#include <cstring>
#include <stdexcept>
#if defined(__linux__) && defined(__x86_64__)
#include <dlfcn.h>
#endif

namespace umr {
namespace {
class VertexReductionProfile {
public:
  explicit VertexReductionProfile(const at::Tensor& a, const at::Tensor& b) {
#if defined(__linux__) && defined(__x86_64__)
    if (!a.is_cpu() || !b.is_cpu() || !at::hasMKL()) return;
    initialize_aten_runtime();
    static const auto api = [] {
      // The lowercase exported name is the Fortran-by-reference ABI. The
      // public C header maps mkl_set_num_threads_local to this mixed-case name.
      auto symbol = dlsym(RTLD_DEFAULT, "MKL_Set_Num_Threads_Local");
      Dl_info info{};
      if (!symbol || !dladdr(symbol, &info) || !info.dli_fname)
        throw std::runtime_error("body reduction: missing Torch MKL local-thread API");
      const char* name = std::strrchr(info.dli_fname, '/');
      name = name ? name + 1 : info.dli_fname;
      if (std::strcmp(name, "libtorch_cpu.so") != 0)
        throw std::runtime_error("body reduction: local-thread provider is not Torch");
      return reinterpret_cast<int (*)(int)>(symbol);
    }();
    set_local_ = api;
    previous_ = set_local_(1);
#else
    (void)a;
    (void)b;
#endif
  }
  ~VertexReductionProfile() { if (set_local_) set_local_(previous_); }
  VertexReductionProfile(const VertexReductionProfile&) = delete;
  VertexReductionProfile& operator=(const VertexReductionProfile&) = delete;
private:
  int (*set_local_)(int) = nullptr;
  int previous_ = 0;
};
}

at::Tensor body_joint_regression(const at::Tensor& vertices,
                                 const at::Tensor& regressor) {
  const VertexReductionProfile profile(vertices, regressor);
  // Do not split batches or repack the regressor: C/Fortran strides and folded
  // batch dimensions select different original GEMM kernels/reduction orders.
  return at::einsum("bik,ji->bjk", {vertices, regressor});
}

at::Tensor body_expression_joint_regression(const at::Tensor& regressor,
                                            const at::Tensor& expression_dirs) {
  const VertexReductionProfile profile(regressor, expression_dirs);
  return at::einsum("jv,vck->jck", {regressor, expression_dirs});
}
at::Tensor body_pose_blend_local(const at::Tensor& feature,
                                 const at::Tensor& posedirs) {
  const VertexReductionProfile profile(feature, posedirs);
  return at::matmul(feature, posedirs);
}

}
