#include "object_motion.hpp"
#include "numpy_gaussian.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <stdexcept>
#if HTMR_HOI_ILP64
using MotionBlasInt=std::int64_t;
#else
using MotionBlasInt=int;
#endif
extern "C" double HTMR_HOI_DDOT(MotionBlasInt,const double*,MotionBlasInt,const double*,MotionBlasInt);
namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char*m){if(!ok)throw std::invalid_argument(m);}
void poses_valid(std::span<const Pose> poses){for(const auto&p:poses)require(p.allFinite(),"HOI nonfinite smoothing pose");}
Eigen::Vector4d quaternion_xyzw(const Mat3&r){const auto q=htmr::emr::scipy_orthogonal_quaternion(r);return {q(1),q(2),q(3),q(0)};}
Mat3 quaternion_matrix(const Eigen::Vector4d&q){
  const double x=q(0),y=q(1),z=q(2),w=q(3);
  const double x2=x*x,y2=y*y,z2=z*z,w2=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
  Mat3 r;r<<x2-y2-z2+w2,2*(xy-zw),2*(xz+yw),2*(xy+zw),-x2+y2-z2+w2,2*(yz-xw),2*(xz-yw),2*(yz+xw),-x2-y2+z2+w2;return r;
}
Mat3 rotvec_matrix(const Vec3&v){
  const double angle=htmr::emr::detail::scipy_norm3(v(0),v(1),v(2));
  const double scale=angle<=1e-3?.5-angle*angle/48.+angle*angle*angle*angle/3840.:std::sin(angle/2)/angle;
  return quaternion_matrix({scale*v(0),scale*v(1),scale*v(2),std::cos(angle/2)});
}
Vec3 matrix_rotvec(const Mat3&r){
  auto q=quaternion_xyzw(r);
  if(q(3)<0 || (q(3)==0 && (q(0)<0 || (q(0)==0 && (q(1)<0 || (q(1)==0 && q(2)<0))))))q=-q;
  const double n=htmr::emr::detail::scipy_norm3(q(0),q(1),q(2)),angle=2*std::atan2(n,q(3));
  const double scale=angle<=1e-3?2.+angle*angle/12.+7.*angle*angle*angle*angle/2880.:angle/std::sin(angle/2);
  return scale*q.head<3>();
}
Mat3 einsum_product(const Mat3&a,const Mat3&b){Mat3 out;
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)out(i,j)=(a(i,0)*b(0,j)+a(i,1)*b(1,j))+a(i,2)*b(2,j);
  return out;
}
}
Mat3 rotation_vector_matrix(const Vec3&v){require(v.allFinite(),"HOI nonfinite rotation vector");return rotvec_matrix(v);}
Mat3 fractional_rotation(const Mat3&r,double fraction){
  require(r.allFinite()&&std::isfinite(fraction),"HOI invalid fractional rotation");
  return rotvec_matrix(matrix_rotvec(r)*fraction);
}
std::vector<Pose> smooth_object_poses(std::span<const Pose> input,double sigma){
  require(std::isfinite(sigma),"HOI nonfinite pose sigma");poses_valid(input);
  std::vector<Pose> out(input.begin(),input.end());if(sigma<=0 || input.empty())return out;
  Matrix p(input.size(),3),q(input.size(),4);
  for(size_t t=0;t<input.size();++t){p.row(t)=input[t].block<3,1>(0,3).transpose();q.row(t)=quaternion_xyzw(input[t].block<3,3>(0,0)).transpose();}
  for(int t=1;t<q.rows();++t){const Eigen::Vector4d current=q.row(t).transpose(),previous=q.row(t-1).transpose();if(HTMR_HOI_DDOT(4,current.data(),1,previous.data(),1)<0)q.row(t)=-q.row(t);}
  p=numpy_gaussian_filter(p,sigma);q=numpy_gaussian_filter(q,sigma);
  for(size_t t=0;t<input.size();++t){
    Eigen::Vector4d qt=q.row(t).transpose();
    // Original smooth_poses normalizes in NumPy, then Rotation.from_quat normalizes again.
    const double n=std::sqrt(((qt(0)*qt(0)+qt(1)*qt(1))+qt(2)*qt(2))+qt(3)*qt(3));
    require(n>0,"HOI zero filtered quaternion");qt/=n;
    qt/=htmr::emr::detail::scipy_norm4(qt(0),qt(1),qt(2),qt(3));
    out[t].block<3,1>(0,3)=p.row(t).transpose();out[t].block<3,3>(0,0)=quaternion_matrix(qt);
  }
  return out;
}
std::vector<Mat3> blend_rotations(std::span<const Mat3> from,std::span<const Mat3> to,const Vector&w){
  require(from.size()==to.size()&&from.size()==static_cast<size_t>(w.size())&&w.allFinite(),"HOI rotation blend shape/weights");std::vector<Mat3> out;out.reserve(from.size());
  for(size_t t=0;t<from.size();++t){require(from[t].allFinite()&&to[t].allFinite(),"HOI nonfinite blend rotation");
    const Mat3 relative=einsum_product(from[t].transpose(),to[t]);
    out.push_back(einsum_product(from[t],rotvec_matrix(matrix_rotvec(relative)*w(t))));
  }return out;
}
std::vector<Pose> smooth_off_contact(std::span<const Pose> input,std::span<const unsigned char> contact,int ramp,double ps,double rs){
  require(input.size()==contact.size()&&std::isfinite(ps)&&std::isfinite(rs),"HOI off-contact smoothing inputs");poses_valid(input);
  std::vector<Pose> out(input.begin(),input.end());if(ps<=0 && rs<=0)return out;
  const Vector c=contact_blend(contact,ramp);
  if(ps>0){const auto p=smooth_object_poses(input,ps);for(size_t t=0;t<input.size();++t)out[t].block<3,1>(0,3)=c(t)*input[t].block<3,1>(0,3)+(1-c(t))*p[t].block<3,1>(0,3);}
  if(rs>0){const auto p=smooth_object_poses(input,rs);std::vector<Mat3> a,b;for(size_t t=0;t<input.size();++t){a.push_back(input[t].block<3,3>(0,0));b.push_back(p[t].block<3,3>(0,0));}
    const auto r=blend_rotations(a,b,Vector::Ones(c.size())-c);for(size_t t=0;t<input.size();++t)out[t].block<3,3>(0,0)=r[t];}
  return out;
}
}
