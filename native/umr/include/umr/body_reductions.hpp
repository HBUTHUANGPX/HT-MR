#pragma once
#include <ATen/core/Tensor.h>

namespace umr {
// Preserve original einsum shape/stride/batch semantics. On Linux x86-64 CPU
// with Torch MKL, only these long vertex contractions use the original local
// single-worker reduction profile; global ATen/OpenMP thread counts stay intact.
at::Tensor body_joint_regression(const at::Tensor& vertices,
                                 const at::Tensor& regressor);
at::Tensor body_expression_joint_regression(const at::Tensor& regressor,
                                            const at::Tensor& expression_dirs);
// Explicit recorded pose-blend GEMM context; callers retain their ambient
// thread profile unless they select this operation. Global threads stay intact.
at::Tensor body_pose_blend_local(const at::Tensor& feature,
                                 const at::Tensor& posedirs);
}
