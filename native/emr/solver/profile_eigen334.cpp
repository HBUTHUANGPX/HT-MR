#include "profile_bridge.hpp"
#include "emr/profiling.hpp"
#define ELASTIQP_PROFILE_SCOPE(name) HTMR_PROFILE_SCOPE(name)
// Namespace isolation prevents weak Eigen/ElastiQP template symbols from
// coalescing with the system-Eigen implementations elsewhere in the process.
#define Eigen htmr_qp_eigen334
#define elastiqp htmr_qp_elastiqp334
#include <elastiqp/elastiqp.hpp>
#undef elastiqp
#undef Eigen
#include <algorithm>

namespace htmr::emr::profile {
namespace {
Solution copy(const htmr_qp_elastiqp334::Solution& s,bool diagnostics=true) {
  Solution out;
  auto vector=[](const auto& v){
    std::vector<double> result(static_cast<std::size_t>(v.size()));
    for(int i=0;i<v.size();++i) result[i]=v[i];
    return result;
  };
  out.x=vector(s.x);out.y=vector(s.y);
  out.z=vector(s.z);
  if(diagnostics){out.t=vector(s.t);out.z_t=vector(s.z_t);}
  out.status=static_cast<int>(s.status);out.converged=s.converged;
  out.iters=s.iters;out.outer_iters=s.outer_iters;
  out.n_active=s.n_active;out.n_saturated=s.n_saturated;
  out.primal_obj=s.primal_obj;out.primal_res=s.primal_res;
  out.dual_res=s.dual_res;out.duality_gap=s.duality_gap;
  return out;
}
}
Result solve(int n,int m,int p,const double* Q,const double* c,
    const double* A,const double* b,const double* G,const double* h,
    const double* penalty,const double* x,const double* y,const double* z,
    bool warm,double eps_abs,int max_iter,bool ruiz,double target_kappa,bool diagnostics) {
  using namespace htmr_qp_eigen334;
  using Mat=Map<const MatrixXd>;
  using Vec=Map<const VectorXd>;
  thread_local htmr_qp_elastiqp334::das::Solver solver;
  solver.settings.eps_abs=eps_abs;solver.settings.max_iter=max_iter;
  solver.settings.ruiz=ruiz;
  solver.setup(Mat(Q,n,n),Vec(c,n),Mat(A,m,n),Vec(b,m),
               Mat(G,p,n),Vec(h,p),Vec(penalty,p));
  if(warm) solver.set_warm_start(Vec(x,n),Vec(y,m),Vec(z,p));
  Result result;
  result.tight=copy(solver.solve(diagnostics),diagnostics);
  if(!diagnostics)return result;
  result.relaxed=(target_kappa>0&&p>0)
    ?copy(solver.relax(target_kappa,std::min(eps_abs,1e-6),50)):result.tight;
  return result;
}
}
