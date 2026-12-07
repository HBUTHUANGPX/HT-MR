#pragma once
// Only native NumPy-compatible consumers include this header. Do not redirect
// ATen's own LAPACK calls: its MKL numerics belong to the Torch contract.
#ifdef UMR_ISOLATED_NUMPY_LAPACK
#define dgesdd_64_ umr_numpy_dgesdd_64_
#define dgesv_64_ umr_numpy_dgesv_64_
#define dgetrf_64_ umr_numpy_dgetrf_64_
#endif
