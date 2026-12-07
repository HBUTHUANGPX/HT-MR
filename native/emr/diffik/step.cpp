// frax f5e87ab: ik/solver.py DiffIKSolver step/converge, core/robot.py integrate.
#include "step.hpp"
#ifdef HTMR_EMR_FAST_BACKEND
#include "emr/solver/fast_backend.hpp"
#endif
#include <cmath>
#include <limits>
#include <stdexcept>
namespace htmr::emr {
bool fast_solver_available() noexcept {
#if defined(HTMR_EMR_FAST_BACKEND) && (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__)
 return __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
#else
 return false;
#endif
}
void reset_fast_solver(){
 if(!fast_solver_available())throw std::runtime_error("FAST requires an enabled AVX2/FMA backend and compatible CPU");
#ifdef HTMR_EMR_FAST_BACKEND
 fast_backend::reset();
#endif
}
namespace {
StepResult solve(const State&s,const Linearize&linearize,const QpOptions&o){
 auto l=linearize(s.q);auto tight_options=o;
 if(o.fast){
  if(!fast_solver_available())throw std::runtime_error("FAST requires an enabled AVX2/FMA backend and compatible CPU");
#ifdef HTMR_EMR_FAST_BACKEND
  const auto&q=l.qp;const auto n=q.c.size(),m=q.b.size(),p=q.h.size();
  if(n<=0||n>=std::numeric_limits<int>::max()||m>std::numeric_limits<int>::max()||p>std::numeric_limits<int>::max()||q.P.rows()!=n||q.P.cols()!=n||q.A.rows()!=m||q.A.cols()!=n||q.G.rows()!=p||q.G.cols()!=n||q.penalty.size()!=p)
   throw std::invalid_argument("FAST QP shape mismatch");
  if(s.warm.x.size()!=n||s.warm.y.size()!=m||s.warm.z.size()!=p)throw std::invalid_argument("FAST warm-start shape mismatch");
  PrimalDualResult r;r.x.resize(n);r.y.resize(m);r.z.resize(p);
  fast_backend::Settings settings;settings.eps_abs=o.eps_abs;settings.max_iter=o.max_iter;settings.ruiz=o.ruiz;
  settings.reuse=o.fast_reuse;settings.ruiz_refresh_ratio=o.fast_ruiz_refresh_ratio;
  const auto result=fast_backend::solve(static_cast<int>(n),static_cast<int>(m),static_cast<int>(p),q.P.data(),q.c.data(),q.A.data(),q.b.data(),q.G.data(),q.h.data(),q.penalty.data(),s.warm.x.data(),s.warm.y.data(),s.warm.z.data(),r.x.data(),r.y.data(),r.z.data(),settings);
  return {{s.q,{r.x,r.y,r.z}},r.x,result.iters,result.converged!=0,l.cost};
#endif
 }
 // DiffIK only consumes the tight solution; relaxation has no trajectory consumer.
 tight_options.target_kappa=0.;auto r=solve_qp_primal_dual(l.qp,s.warm,tight_options);
 return {{s.q,{r.x,r.y,r.z}},r.x,r.iters,r.converged!=0,l.cost};
}
}
StepResult step(const State&s,const Linearize&l,const Integrate&i,double dt,const QpOptions&o){
 auto r=solve(s,l,o);r.state.q=i(s.q,r.velocity,dt);return r;
}
Convergence converge(const State&s,const Linearize&l,const Integrate&i,int max_iters,double dt_max,double tol,const QpOptions&o){
 auto current=solve(s,l,o);double dt=dt_max;const double dt_min=1e-3*dt_max;
 bool done=current.velocity.cwiseAbs().maxCoeff()<=tol;int count=0;
 while(!done && count<max_iters){
  auto candidate=current.state;candidate.q=i(current.state.q,current.velocity,dt);
  auto next=solve(candidate,l,o);const bool accept=next.cost<current.cost;
  if(accept)current=std::move(next);
  dt=accept?std::min(2.*dt,dt_max):.5*dt;
  done=(accept && current.velocity.cwiseAbs().maxCoeff()<=tol)||dt<dt_min;++count;
 }
 return {current.state,count};
}
Eigen::VectorXd integrate_quaternion_base(const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt){
 return integrate_quaternion_base_context(q,v,dt).q;
}
namespace {
QuaternionIntegration integrate_context(const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt,bool scan){
 if(q.size()<7 || v.size()!=q.size()-1)throw std::invalid_argument("floating-base integration shape");
 Eigen::VectorXd out(q.size());
#if defined(__linux__) && defined(__x86_64__)
 // Match the pinned XLA CPU fusion, including the operand selected for FMA
 // in reductions and quaternion products (verified against emitted code).
 for(int k=0;k<3;++k)out[k]=std::fma(v[k],dt,q[k]);
 const Eigen::Vector3d r=v.segment(3,3)*dt;
 const double sq=std::fma(r[2],r[2],std::fma(r[0],r[0],r[1]*r[1]));
 const bool small=sq<1e-8;const double theta=std::sqrt(small?1.:sq);
 const double w=small?std::fma(-.125,sq,1.):std::cos(theta*.5);
 const double scale=small?std::fma(-1./48.,sq,.5):std::sin(theta*.5)/theta;
 const double scaled_dt=scale*dt;
 const double x=scan?v[3]*scaled_dt:scale*r[0],y=scan?v[4]*scaled_dt:scale*r[1],z=scan?v[5]*scaled_dt:scale*r[2];
 const double a=q[3],b=q[4],c=q[5],d=q[6];
 out[3]=std::fma(-d,z,std::fma(-c,y,std::fma(a,w,-(b*x))));
 out[4]=std::fma(-d,y,std::fma(c,z,std::fma(b,w,a*x)));
 out[5]=std::fma(x,d,std::fma(w,c,std::fma(a,y,-(b*z))));
 out[6]=std::fma(d,w,std::fma(-c,x,std::fma(b,y,a*z)));
 const double norm=std::sqrt(std::fma(out[6],out[6],std::fma(out[5],out[5],std::fma(out[3],out[3],out[4]*out[4]))));
 const Eigen::Vector4d raw=out.segment<4>(3);
 out.segment(3,4)/=norm;
 const double fk_norm=std::sqrt(std::fma(out[6],out[6],std::fma(out[5],out[5],std::fma(out[3],out[3],out[4]*out[4]))));
 // Actual Offline broadcast_divide_fusion.1 multiplies the two denominators
 // before division. Stored q still contains raw/norm; do not renormalize the
 // returned FK quaternion at its matrix consumer.
 const Eigen::Vector4d fk_quaternion=raw/(norm*fk_norm);
 for(Eigen::Index k=7;k<q.size();++k)out[k]=std::fma(v[k-1],dt,q[k]);
 return {std::move(out),fk_quaternion};
#else
 if(scan)throw std::invalid_argument("whole-scan integration requires Linux x86-64");
 out.head(3)=q.head(3)+v.head(3)*dt;
 const Eigen::Vector3d r=v.segment(3,3)*dt;const double sq=r.dot(r);
 const bool small=sq<1e-8;const double theta=std::sqrt(small?1.:sq);
 const double w=small?1.-sq/8.:std::cos(theta/2.);const double scale=small?.5-sq/48.:std::sin(theta/2.)/theta;
 const double x=scale*r[0],y=scale*r[1],z=scale*r[2];
 const double a=q[3],b=q[4],c=q[5],d=q[6];
 out[3]=a*w-b*x-c*y-d*z;out[4]=a*x+b*w+c*z-d*y;
 out[5]=a*y-b*z+c*w+d*x;out[6]=a*z+b*y-c*x+d*w;
 const double norm=out.segment(3,4).norm();
 out.segment(3,4)/=norm;out.tail(q.size()-7)=q.tail(q.size()-7)+v.tail(v.size()-6)*dt;
 const Eigen::Vector4d fk_quaternion=out.segment<4>(3).normalized();
 return {std::move(out),fk_quaternion};
#endif
}
} // namespace
QuaternionIntegration integrate_quaternion_base_context(const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt){
 return integrate_context(q,v,dt,false);
}
QuaternionIntegration integrate_quaternion_base_scan_context(const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt){
 return integrate_context(q,v,dt,true);
}
}
