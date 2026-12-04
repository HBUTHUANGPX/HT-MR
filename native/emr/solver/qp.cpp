#include "qp.hpp"
#include <algorithm>
#include <stdexcept>
namespace htmr::emr {
QpResult solve_qp(const Qp& q,const std::optional<WarmStart>& warm,const QpOptions& options) {
 const auto n=q.c.size(),m=q.b.size(),p=q.h.size();
 if(q.P.rows()!=n || q.P.cols()!=n || q.A.rows()!=m || q.A.cols()!=n || q.G.rows()!=p || q.G.cols()!=n || q.penalty.size()!=p)
  throw std::invalid_argument("EMR QP shape mismatch");
 if(warm && (warm->x.size()!=n || warm->y.size()!=m || warm->z.size()!=p))
  throw std::invalid_argument("EMR warm-start shape mismatch");
 elastiqp::das::Solver solver;
 solver.settings.eps_abs=options.eps_abs;
 solver.settings.max_iter=options.max_iter;
 solver.settings.ruiz=options.ruiz;
 solver.setup(q.P,q.c,q.A,q.b,q.G,q.h,q.penalty);
 if(warm) solver.set_warm_start(warm->x,warm->y,warm->z);
 QpResult result;
 result.tight=solver.solve();
 result.relaxed=(options.target_kappa>0 && p>0)?solver.relax(options.target_kappa,std::min(options.eps_abs,1e-6),50):result.tight;
 return result;
}
}
