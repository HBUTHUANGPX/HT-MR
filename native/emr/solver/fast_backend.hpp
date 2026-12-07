#pragma once

// Standalone translation unit: compile fast_backend.cpp with
// -O3 -mavx2 -mfma -ffp-contract=fast, and Eigen + vendor/elastiqp include roots.
// No Eigen or vendor types cross this boundary. Matrices are contiguous,
// column-major doubles; buffers need no special alignment.
namespace htmr::emr::fast_backend {

struct Settings {
  double eps_abs = 1e-5;
  int max_iter = 10000;
  bool ruiz = true;
  // 0 keeps initial scaling throughout a trajectory; positive values use the
  // vendor's scaling-drift refresh threshold (default 4).
  double ruiz_refresh_ratio = 4.0;
  bool reuse = true;
};

struct SolveResult {
  int iters;
  int converged;
};

// Inputs are ALREADY weighted: WJ = diag(weight)*J, wd = weight*desired.
// error = wd.squaredNorm(); P = WJ^T*WJ + diag(reg + damping*error);
// c = -WJ^T*wd. Both triangles of P are written. Constraint violation costs
// are deliberately left to the caller; this function has no constraint data.
// rows,n >= 0. P has n*n entries, c/reg have n, error has one.
// Inputs and outputs must not overlap. Zero-sized buffers may be null.
void assemble(int rows, int n, const double* weighted_J,
              const double* weighted_desired, const double* reg,
              double damping, double* P, double* c, double* error);

// Solve min 0.5*x^T*P*x + c^T*x with A*x=b and elastic G*x<=h.
// P:n*n, c:n, A:m*n, b:m, G:p*n, h/penalty:p; n>0, m,p>=0.
// Penalties retain vendor semantics, including +infinity for hard rows.
// All QP inputs are copied into solver-owned storage and remain unmodified.
// x:n, y:m, z:p are caller-owned output buffers. Zero-sized buffers may be
// null. No explicit warm start: all warm pointers null. Otherwise warm_x
// and every nonempty warm_y/warm_z must be supplied; these may alias x/y/z.
// Other inputs and outputs must not overlap.
//
// One solver per calling thread. With reuse enabled and matching dimensions
// and settings, update through vendor setters, retaining scaling and internal
// warm state. Otherwise perform full setup. A nonconverged solve invalidates
// the cache. Returns the tight solution only, using vendor solve(false).
// Invalid dimensions, required null pointers or invalid settings throw
// std::invalid_argument; allocation/vendor exceptions propagate.
SolveResult solve(int n, int m, int p,
                  const double* P, const double* c,
                  const double* A, const double* b,
                  const double* G, const double* h, const double* penalty,
                  const double* warm_x, const double* warm_y,
                  const double* warm_z, double* x, double* y, double* z,
                  const Settings& settings = {});

// Call on the solving thread at the start of EVERY new trajectory, including
// trajectories of identical shape. Forces next solve to set up from scratch;
// retains allocated capacity and does not affect other threads.
void reset() noexcept;

}  // namespace htmr::emr::fast_backend
