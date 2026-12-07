#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
// All arrays borrowed until return. One serially-owned context accepts independent jobs.
// KKT is unregularized upper triangular CSC; factors are regularized permuted LDL.
typedef struct {
  size_t n;
  const size_t *lp,*li;
  const double *lx;
  const size_t *perm;
  const double *dinv;
  const size_t *kp,*ki;
  const double *kx,*rhs,*initial_e,*initial_dx;
  uint64_t generation;
  double reltol,abstol,stopratio;
  size_t maxiter;
  int enabled,trace;
  // Output words: success,count,swap parity,x[n],e[n],dx[n],trace records.
  // Each trace record: event,norme bits,ratio/normb bits,x[n],e[n],dx[n].
  // Events:0 initial solve;1 initial residual;2 tolerance stop;3 nonfinite;
  // 4 stop+swap;5 stop without swap;6 continue+swap.
  uint64_t *output;
  size_t output_words;
} UmrRefineJob;
int umr_gpu_refine_batch_v4(void *batch,const UmrRefineJob *jobs,size_t count);
// Whole-solver staging hook. It creates one shared coordinator and CUDA context on first use.
// UMR_GPU_REFINE_CUBIN must name the v4 module. Errors return nonzero, never fallback.
int umr_refine_call_v4(const UmrRefineJob *job);
typedef struct {
  uint32_t abi_version,reserved;
  uint64_t requests,batches,lifetime_max_batch,cache_hits,shadow_requests,replace_requests,failures;
} UmrRefineStatsV4;
int umr_refine_get_stats_v4(UmrRefineStatsV4 *stats,size_t bytes);
int umr_refine_initialize_v4(void);

#ifdef __cplusplus
}
#endif
