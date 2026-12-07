#pragma once
#include <cstddef>
namespace htmr::emr::detail {
// Row-major weighted Jacobian input and Gram output. No Eigen types cross this
// boundary: this kernel has its own vector ABI and template namespace.
// Uses the pinned one-device PJRT thread-pool policy (PJRT_NPROC, then NPROC,
// otherwise CPU affinity, capped at 256). Like a PJRT client, the pool is created
// once, on first use; its concurrency is part of the floating-point profile.
// The verified 4..256 row, 4..41 column region uses DefaultDevice; all
// other shapes retain the pool contraction and its reduction tree.
void xla_avx_gram(const double* weighted,double* output,std::ptrdiff_t rows,std::ptrdiff_t cols);
}
