// EMR constraints.py AccelSmoothRetargeter: preserve same-substep history.
#include "smooth_step.hpp"
#include <stdexcept>
namespace htmr::emr {
SmoothState smooth_step(const SmoothState&s,const Linearize&base,const Integrate&integrate,double dt,const SmoothSettings&settings,const Eigen::VectorXd&activity,const std::optional<Eigen::Vector3d>&root_velocity,const QpOptions&o){
 const auto nv=s.previous_velocity.cols();if(settings.accel_weight.size()!=nv||activity.size()!=nv)throw std::invalid_argument("smooth state dimensions");
 SmoothState out=s;out.activity=activity;
 for(int k=0;k<s.previous_velocity.rows();++k){
  Eigen::VectorXd previous=s.previous_velocity.row(k).transpose(),reference=previous;
  if(root_velocity){if(nv<3)throw std::invalid_argument("root velocity dimensions");if(k==0)reference.head(3)=*root_velocity;else reference.head(3).setZero();}
  Linearize linearize=[&](const Eigen::VectorXd&q){auto l=base(q);l.qp.P.diagonal()+=settings.accel_weight;l.qp.c-=settings.accel_weight.cwiseProduct(reference);
   if(settings.local_weight!=0.){Eigen::VectorXd lam=settings.local_weight*activity;l.qp.P.diagonal()+=lam;l.qp.c-=lam.cwiseProduct(previous);}return l;};
  auto r=step(out.state,linearize,integrate,dt,o);out.state=std::move(r.state);out.previous_velocity.row(k)=r.velocity.transpose();
 }return out;
}
}
