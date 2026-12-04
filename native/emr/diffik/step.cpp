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
 if(q.size()<7 || v.size()!=q.size()-1)throw std::invalid_argument("floating-base integration shape");
 Eigen::VectorXd out(q.size());out.head(3)=q.head(3)+v.head(3)*dt;
 const Eigen::Vector3d r=v.segment(3,3)*dt;const double sq=r.dot(r);
 const bool small=sq<1e-8;const double theta=std::sqrt(small?1.:sq);
 const double w=small?1.-sq/8.:std::cos(theta/2.);const double scale=small?.5-sq/48.:std::sin(theta/2.)/theta;
 const double x=scale*r[0],y=scale*r[1],z=scale*r[2];
 const double a=q[3],b=q[4],c=q[5],d=q[6];
 out[3]=a*w-b*x-c*y-d*z;out[4]=a*x+b*w+c*z-d*y;
 out[5]=a*y-b*z+c*w+d*x;out[6]=a*z+b*y-c*x+d*w;
 out.segment(3,4)/=out.segment(3,4).norm();out.tail(q.size()-7)=q.tail(q.size()-7)+v.tail(v.size()-6)*dt;return out;
}
}
