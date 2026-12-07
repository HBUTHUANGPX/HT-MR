#pragma once
#include <vector>

// No Eigen types cross this boundary: the optional wheel profile uses an older
// Eigen in a separate namespace, while callers retain the project's Eigen ABI.
namespace htmr::emr::profile {
struct Solution {
  std::vector<double> x,t,y,z,z_t;
  int status,converged,iters,outer_iters,n_active,n_saturated;
  double primal_obj,primal_res,dual_res,duality_gap;
};
struct Result { Solution tight,relaxed; };
Result solve(int n,int m,int p,const double* Q,const double* c,
    const double* A,const double* b,const double* G,const double* h,
    const double* penalty,const double* x,const double* y,const double* z,
    bool warm,double eps_abs,int max_iter,bool ruiz,double target_kappa,bool diagnostics=true);
}
