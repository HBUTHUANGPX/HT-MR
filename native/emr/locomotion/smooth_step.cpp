// EMR constraints.py AccelSmoothRetargeter: preserve same-substep history.
#include "smooth_step.hpp"
#include <stdexcept>
#include <cmath>
namespace htmr::emr {
void add_velocity_reference(Qp&qp,const Eigen::VectorXd&weight,const Eigen::VectorXd&reference){
 if(qp.c.size()!=weight.size()||reference.size()!=weight.size()||qp.P.rows()!=weight.size()||qp.P.cols()!=weight.size())throw std::invalid_argument("velocity reference dimensions");
 qp.P.diagonal()+=weight;
#if defined(__linux__) && defined(__x86_64__)
 for(Eigen::Index k=0;k<weight.size();++k)qp.c[k]=std::fma(-weight[k],reference[k],qp.c[k]);
#else
 qp.c-=weight.cwiseProduct(reference);
#endif
}
SmoothState smooth_step(const SmoothState&s,const Linearize&base,const Integrate&integrate,double dt,const SmoothSettings&settings,const Eigen::VectorXd&activity,const std::optional<Eigen::Vector3d>&root_velocity,const QpOptions&o){
 const auto nv=s.previous_velocity.cols();if(settings.accel_weight.size()!=nv||activity.size()!=nv)throw std::invalid_argument("smooth state dimensions");
 SmoothState out=s;out.activity=activity;
 for(int k=0;k<s.previous_velocity.rows();++k){
  Eigen::VectorXd previous=s.previous_velocity.row(k).transpose(),reference=previous;
  if(root_velocity){if(nv<3)throw std::invalid_argument("root velocity dimensions");if(k==0)reference.head(3)=*root_velocity;else reference.head(3).setZero();}
  Linearize linearize=[&](const Eigen::VectorXd&q){auto l=base(q);add_velocity_reference(l.qp,settings.accel_weight,reference);
   if(settings.local_weight!=0.){Eigen::VectorXd lam=settings.local_weight*activity;add_velocity_reference(l.qp,lam,previous);}return l;};
  auto r=step(out.state,linearize,integrate,dt,o);out.state=std::move(r.state);out.previous_velocity.row(k)=r.velocity.transpose();
 }return out;
}
}
