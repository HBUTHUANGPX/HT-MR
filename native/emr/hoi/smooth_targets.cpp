#include "smooth_targets.hpp"
#include "numpy_gaussian.hpp"
#include "numpy_math.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
using V=Eigen::Vector3d;
double dot(const V&a,const V&b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
double norm(const V&v){return std::sqrt(dot(v,v));}
V unit(const V&v){return v/std::max(norm(v),1e-12);}
}
HoiSmoothTargets hoi_smooth_targets(const HumanMotion&body,double scale,const Eigen::Matrix3d&offset,
 const Eigen::Vector2d&lo,const Eigen::Vector2d&hi,double sigma,double still,double moving){
 const size_t T=body.num_frames(),J=body.joint_names.size();
 if(T<2||body.rotations.size()!=T*J||!std::isfinite(scale)||!offset.allFinite()||!(moving>still)||!std::isfinite(sigma))
  throw std::invalid_argument("HOI smooth targets: invalid motion/options");
 HoiSmoothTargets out;out.hip_xy.resize(T);out.knee_flex.resize(T);out.head_still_human.resize(T);out.head_still_weight.resize(T);out.elbow_directions.resize(T);out.elbow_torso.resize(T);
 const auto lh=body.index("left_hip"),rh=body.index("right_hip"),head=body.index("head"),torso=body.index("spine3");
 Eigen::MatrixXd knees(T,2),heads(T,3);
 for(size_t t=0;t<T;++t){
  const auto base=t*J;const V hips=(body.positions[base+lh]+body.positions[base+rh])*.5;
  out.hip_xy[t]=scale*hips.head<2>();out.head_still_human[t]=scale*body.positions[base+head];heads.row(t)=out.head_still_human[t].transpose();
  const auto&r=body.rotations[base+torso];auto&target=out.elbow_torso[t];
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)target(i,j)=
   (r(i,0)*offset(0,j)+r(i,1)*offset(1,j))+r(i,2)*offset(2,j);
 }
 int side=0;for(const std::string sd:{"left","right"}){
  const auto h=body.index(sd+"_hip"),k=body.index(sd+"_knee"),a=body.index(sd+"_ankle"),s=body.index(sd+"_shoulder"),e=body.index(sd+"_elbow");
  for(size_t t=0;t<T;++t){const auto base=t*J;V lateral=body.rotations[base+h].col(0);
   if(!lateral.allFinite()||norm(lateral)<.5)lateral=body.positions[base+lh]-body.positions[base+rh];
   const V u=unit(lateral);V thigh=body.positions[base+k]-body.positions[base+h],shank=body.positions[base+a]-body.positions[base+k];
   thigh-=dot(thigh,u)*u;shank-=dot(shank,u)*u;
   const double cosine=dot(thigh,shank)/std::max(norm(thigh)*norm(shank),1e-12);
   knees(t,side)=numpy_acos(std::clamp(cosine,-1.,1.));
   out.elbow_directions[t][side]=unit(body.positions[base+e]-body.positions[base+s]);
  }++side;
 }
 if(sigma>0)knees=numpy_gaussian_filter(knees,sigma);
 for(size_t t=0;t<T;++t)for(int k=0;k<2;++k)out.knee_flex[t][k]=std::min(std::max(knees(t,k),lo[k]+.02),hi[k]);
 heads=numpy_gaussian_filter(heads,1.);
 for(size_t t=0;t<T;++t){V velocity;
  if(t==0)velocity=(heads.row(1)-heads.row(0)).transpose();else if(t+1==T)velocity=(heads.row(t)-heads.row(t-1)).transpose();else velocity=((heads.row(t+1)-heads.row(t-1))/2.).transpose();
  velocity*=body.fps;out.head_still_weight[t]=std::clamp((moving-norm(velocity))/(moving-still),0.,1.);
 }
 return out;
}
}
