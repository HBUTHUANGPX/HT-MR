#pragma once
#include <Eigen/Core>
#include <cmath>
namespace htmr::emr::surface_detail {
// Surface scan integration profile; joint limit clipping remains at the caller.
inline Eigen::VectorXd integrate_surface_configuration(const Eigen::VectorXd& x,const Eigen::VectorXd& v){
  // Preserve the original XLA quaternion exponential/product reduction order.
  Eigen::Vector3d rv=v.segment<3>(3);
  double t2=std::fma(rv[2],rv[2],std::fma(rv[0],rv[0],rv[1]*rv[1]));
  bool small=t2<1e-8;double t=std::sqrt(small?1.:t2);
  double w=small?std::fma(-.125,t2,1.):std::cos(t*.5);
  double s=small?std::fma(-1./48.,t2,.5):std::sin(t*.5)/t;
  double a=s*rv[0],b=s*rv[1],c=s*rv[2];Eigen::Vector4d q;
  q<<std::fma(-x[6],c,std::fma(-x[5],b,std::fma(x[3],w,-x[4]*a))),
     std::fma(-x[6],b,std::fma(x[5],c,std::fma(x[3],a,x[4]*w))),
     std::fma(a,x[6],std::fma(w,x[5],std::fma(x[3],b,-x[4]*c))),
     std::fma(x[6],w,std::fma(-x[5],a,std::fma(x[3],c,x[4]*b)));
  q/=std::sqrt(std::fma(q[3],q[3],std::fma(q[2],q[2],std::fma(q[0],q[0],q[1]*q[1]))));
  Eigen::VectorXd out=x;out.head<3>()+=v.head<3>();out.segment<4>(3)=q;
  out.tail(x.size()-7)=x.tail(x.size()-7)+v.tail(v.size()-6);
  return out;
}
}
