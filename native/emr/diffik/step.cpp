// frax f5e87ab: ik/solver.py DiffIKSolver step/converge, core/robot.py integrate.
#include "step.hpp"
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
namespace {
StepResult solve(const State&s,const Linearize&linearize,const QpOptions&o){
 auto l=linearize(s.q);auto r=solve_qp(l.qp,s.warm,o);
 return {{s.q,{r.tight.x,r.tight.y,r.tight.z}},r.tight.x,r.tight.iters,r.tight.converged!=0,l.cost};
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
