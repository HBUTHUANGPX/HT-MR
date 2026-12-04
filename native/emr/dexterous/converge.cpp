#include "converge.hpp"
#include <algorithm>
#include <stdexcept>
namespace htmr::emr {
namespace {
struct Step {Eigen::VectorXd v;WarmStart warm;double predicted;};
Step step(const DexterousLinearization&d,double radius,const WarmStart&w,const DexterousConvergeOptions&o){
 const auto n=d.c.size(),m=d.h.size();
 if(d.Q.rows()!=n||d.Q.cols()!=n||d.G.rows()!=m||d.G.cols()!=n||d.upper.size()!=n||d.lower.size()!=n||o.trust_scale.size()!=n||o.penalty.size()!=m+2*n)throw std::invalid_argument("dexterous QP dimensions");
 const Eigen::VectorXd cap=radius*o.trust_scale;
 Qp q;q.P=d.Q;q.c=d.c;q.A=Eigen::MatrixXd(0,n);q.b=Eigen::VectorXd(0);q.penalty=o.penalty;
 q.G=Eigen::MatrixXd::Zero(m+2*n,n);q.G.topRows(m)=d.G;q.G.middleRows(m,n).setIdentity();q.G.bottomRows(n)=-Eigen::MatrixXd::Identity(n,n);
 q.h.resize(m+2*n);q.h.head(m)=d.h;q.h.segment(m,n)=d.upper.cwiseMin(cap);q.h.tail(n)=-d.lower.cwiseMax(-cap);
 const auto solution=solve_qp(q,w,o.qp).tight;
 Eigen::VectorXd v=solution.x.cwiseMax(-cap).cwiseMin(cap);
 const double prediction=-(d.c.dot(v)+.5*v.dot(d.Q*v))/o.cost_scale;
 return {std::move(v),{solution.x,solution.y,solution.z},prediction};
}
}
DexterousConvergeResult dexterous_converge(const DexterousProgram&p,const Eigen::VectorXd&initial,int max_iterations,const DexterousConvergeOptions&o,const std::optional<WarmStart>&warm){
 if(!p.evaluate||!p.linearize||!p.integrate_project||o.trust_scale.size()==0||o.cost_scale<=0.)throw std::invalid_argument("invalid dexterous program");
 DexterousConvergeResult out;out.x=initial;out.evaluation=p.evaluate(out.x,{});
 auto data=p.linearize(out.x,out.evaluation);double radius=o.radius;
 WarmStart ws=warm.value_or(WarmStart{Eigen::VectorXd::Zero(data.c.size()),Eigen::VectorXd(0),Eigen::VectorXd::Zero(data.h.size()+2*data.c.size())});
 auto next=step(data,radius,ws,o);bool done=next.v.cwiseAbs().maxCoeff()<=o.tol;
 while(!done&&out.iterations<max_iterations){
  auto trial=p.integrate_project(out.x,next.v);auto evaluated=p.evaluate(trial,out.evaluation.merit);
  const bool accepted=evaluated.merit<out.evaluation.merit;
  radius=accepted?std::min(2.*radius,1.):o.shrink*radius;
  if(accepted){data=p.linearize(trial,evaluated);out.x=std::move(trial);out.evaluation=std::move(evaluated);++out.accepted;}
  // Upstream solves again even when this iteration will terminate.
  next=step(data,radius,next.warm,o);
  done=(accepted&&next.v.cwiseAbs().maxCoeff()<=o.tol)||(radius<o.minimum_radius);
  if(o.stop_relative>0.)done=done||(accepted&&next.predicted<o.stop_relative*out.evaluation.internal_cost);
  ++out.iterations;
 }
 out.warm=std::move(next.warm);return out;
}
}
namespace htmr::emr {
DexterousRescueResult dexterous_rescue(const std::array<Eigen::VectorXd,3>&starts,const std::function<DexterousConvergeResult(const Eigen::VectorXd&)>&solve){
 if(!solve)throw std::invalid_argument("missing rescue solver");
 DexterousRescueResult out{solve(starts[0]),false};
 out.rescued=out.result.evaluation.violation>0.;
 if(out.rescued)for(int i=1;i<3;++i){auto candidate=solve(starts[i]);if(candidate.evaluation.merit<out.result.evaluation.merit){
   // Upstream adds encoded counters only when the rescue wins. A losing
   // attempt consumes work but does not update the recorded counter.
   candidate.iterations+=out.result.iterations;candidate.accepted+=out.result.accepted;
   out.result=std::move(candidate);
 }}
 return out;
}
}
