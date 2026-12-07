#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Pointers are borrowed until the callback returns. The input matrix contains
// the strictly lower CSC factor L in Clarabel order. L.colptr[n] is its nnz.
// The permutation is the original RHS index for each permuted position.
// On success, write n doubles in original order and return zero. A nonzero
// return fails the isolated solver request via its standard C ABI error path.
typedef int (*UmrQdldlSolveCallback)(
    void *userdata, uint64_t generation, size_t n, const size_t *columns, const size_t *rows,
    const double *values, const size_t *permutation, const double *inverse_diagonal,
    const double *rhs, double *output);

// Available only from the isolated Clarabel runtime. Set and clear on each
// worker thread. Userdata and function must outlive that thread's callbacks.
void umr_solver_set_qdldl_callback_v3(UmrQdldlSolveCallback callback, void *userdata);

// A coordinator assembles independent calls into this batch. The arrays remain
// borrowed until umr_gpu_qdldl_solve_batch returns. A handle is serially owned.
typedef struct UmrQdldlSolveJob {
    size_t n;
    const size_t *columns;
    const size_t *rows;
    const double *values;
    const size_t *permutation;
    const double *inverse_diagonal;
    const double *rhs;
    double *output;
    uint64_t generation;  // Unique per numeric factorization in this runtime.
} UmrQdldlSolveJob;

// Returns null on initialization failure.
void *umr_gpu_qdldl_batch_create(const char *cubin);
int umr_gpu_qdldl_solve_batch_v3(void *batch, const UmrQdldlSolveJob *jobs, size_t count);
uint64_t umr_gpu_qdldl_cache_hits_v3(const void *batch);
void umr_gpu_qdldl_batch_destroy(void *batch);

#ifdef __cplusplus
}
#endif
