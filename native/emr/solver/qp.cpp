#include "qp.hpp"
#include <algorithm>
#include <stdexcept>
#ifdef HTMR_EMR_QP_EIGEN334_PROFILE
#include "profile_bridge.hpp"
#endif
namespace htmr::emr {
QpResult solve_qp(const Qp& q,const std::optional<WarmStart>& warm,const QpOptions& options) {
 const auto n=q.c.size(),m=q.b.size(),p=q.h.size();
 if(q.P.rows()!=n || q.P.cols()!=n || q.A.rows()!=m || q.A.cols()!=n || q.G.rows()!=p || q.G.cols()!=n || q.penalty.size()!=p)
  throw std::invalid_argument("EMR QP shape mismatch");
 if(warm && (warm->x.size()!=n || warm->y.size()!=m || warm->z.size()!=p))
  throw std::invalid_argument("EMR warm-start shape mismatch");
#ifdef HTMR_EMR_QP_EIGEN334_PROFILE
 auto raw=profile::solve(n,m,p,q.P.data(),q.c.data(),q.A.data(),q.b.data(),
   q.G.data(),q.h.data(),q.penalty.data(),warm?warm->x.data():nullptr,
   warm?warm->y.data():nullptr,warm?warm->z.data():nullptr,warm.has_value(),
   options.eps_abs,options.max_iter,options.ruiz,options.target_kappa);
 auto copy=[](const profile::Solution& s){
   elastiqp::Solution out;
   auto vector=[](const auto& v){Eigen::VectorXd r(v.size());
     for(std::size_t i=0;i<v.size();++i)r[i]=v[i];return r;};
   out.x=vector(s.x);out.t=vector(s.t);out.y=vector(s.y);
   out.z=vector(s.z);out.z_t=vector(s.z_t);
   out.status=static_cast<elastiqp::Status>(s.status);out.converged=s.converged;
   out.iters=s.iters;out.outer_iters=s.outer_iters;
   out.n_active=s.n_active;out.n_saturated=s.n_saturated;
   out.primal_obj=s.primal_obj;out.primal_res=s.primal_res;
   out.dual_res=s.dual_res;out.duality_gap=s.duality_gap;
   return out;
 };
 return {copy(raw.tight),copy(raw.relaxed)};
#else
 thread_local elastiqp::das::Solver solver;
 solver.settings.eps_abs=options.eps_abs;
 solver.settings.max_iter=options.max_iter;
 solver.settings.ruiz=options.ruiz;
 solver.setup(q.P,q.c,q.A,q.b,q.G,q.h,q.penalty);
 if(warm) solver.set_warm_start(warm->x,warm->y,warm->z);
 QpResult result;
 result.tight=solver.solve();
 result.relaxed=(options.target_kappa>0 && p>0)?solver.relax(options.target_kappa,std::min(options.eps_abs,1e-6),50):result.tight;
 return result;
#endif
}
PrimalDualResult solve_qp_primal_dual(const Qp&q,const std::optional<WarmStart>&warm,const QpOptions&o){
 if(o.target_kappa>0){auto full=solve_qp(q,warm,o);return {std::move(full.tight.x),std::move(full.tight.y),std::move(full.tight.z),full.tight.iters,full.tight.converged};}
 const auto n=q.c.size(),m=q.b.size(),p=q.h.size();
 if(q.P.rows()!=n||q.P.cols()!=n||q.A.rows()!=m||q.A.cols()!=n||q.G.rows()!=p||q.G.cols()!=n||q.penalty.size()!=p)throw std::invalid_argument("EMR QP shape mismatch");
 if(warm&&(warm->x.size()!=n||warm->y.size()!=m||warm->z.size()!=p))throw std::invalid_argument("EMR warm-start shape mismatch");
#ifdef HTMR_EMR_QP_EIGEN334_PROFILE
 auto raw=profile::solve(n,m,p,q.P.data(),q.c.data(),q.A.data(),q.b.data(),q.G.data(),q.h.data(),q.penalty.data(),warm?warm->x.data():nullptr,warm?warm->y.data():nullptr,warm?warm->z.data():nullptr,warm.has_value(),o.eps_abs,o.max_iter,o.ruiz,0.,false);
 auto vector=[](const std::vector<double>&v){Eigen::VectorXd out(v.size());for(size_t i=0;i<v.size();++i)out[i]=v[i];return out;};
 return {vector(raw.tight.x),vector(raw.tight.y),vector(raw.tight.z),raw.tight.iters,raw.tight.converged};
#else
 thread_local elastiqp::das::Solver solver;
 solver.settings.eps_abs=o.eps_abs;solver.settings.max_iter=o.max_iter;solver.settings.ruiz=o.ruiz;
 solver.setup(q.P,q.c,q.A,q.b,q.G,q.h,q.penalty);if(warm)solver.set_warm_start(warm->x,warm->y,warm->z);
 const auto&s=solver.solve(false);return {s.x,s.y,s.z,s.iters,s.converged};
#endif
}

}
