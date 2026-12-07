// EMR locomotion/arms.py. Numerical-byte validation remains pending.
#include "arms.hpp"
#include "emr/human/scipy_math.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
namespace htmr::emr {
namespace {
Eigen::Vector3d einsum(const Eigen::Matrix3d&R,const Eigen::Vector3d&v){Eigen::Vector3d out;for(int i=0;i<3;++i)out[i]=detail::numpy_einsum3(R(i,0),R(i,1),R(i,2),v[0],v[1],v[2]);return out;}
Eigen::Vector3d einsum_transposed(const Eigen::Matrix3d&R,const Eigen::Vector3d&v){Eigen::Vector3d out;for(int i=0;i<3;++i){
#if defined(__linux__) && defined(__x86_64__)
out[i]=(R(0,i)*v[0]+R(1,i)*v[1])+R(2,i)*v[2];
#else
out[i]=std::fma(R(2,i),v[2],std::fma(R(1,i),v[1],R(0,i)*v[0]));
#endif
}return out;}
Eigen::Matrix3d mm(const Eigen::Matrix3d&a,const Eigen::Matrix3d&b){Eigen::Matrix3d out;for(int i=0;i<3;++i)for(int j=0;j<3;++j){double sum=a(i,0)*b(0,j);bool fused=i<2;
#if defined(__linux__) && defined(__x86_64__)
fused=true;
#endif
if(fused){sum=std::fma(a(i,1),b(1,j),sum);sum=std::fma(a(i,2),b(2,j),sum);}else{sum+=a(i,1)*b(1,j);sum+=a(i,2)*b(2,j);}out(i,j)=sum;}return out;}

double npdot(const Eigen::Vector3d&a,const Eigen::Vector3d&b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
double npnorm(const Eigen::Vector3d&a){return std::sqrt(npdot(a,a));}
Eigen::Vector3d unit(const Eigen::Vector3d&v){return v/std::max(npnorm(v),1e-12);}
Eigen::Matrix3d frame(const Eigen::Vector3d&a0,const Eigen::Vector3d&n0){Eigen::Vector3d a=unit(a0),n=unit(n0-npdot(n0,a)*a);Eigen::Matrix3d R;R.col(0)=a;R.col(1)=n;R.col(2)=a.cross(n);return R;}
Eigen::Vector3d median(const std::vector<Eigen::Vector3d>&points){Eigen::Vector3d m;for(int k=0;k<3;++k){std::vector<double>x;for(const auto&p:points)x.push_back(p[k]);std::sort(x.begin(),x.end());const auto n=x.size();m[k]=n%2?x[n/2]:(x[n/2-1]+x[n/2])*.5;}return m;}
}
std::vector<std::pair<Eigen::Matrix3d,Eigen::Matrix3d>> bone_arm_rotations(const std::vector<ArmFrame>&input,const Eigen::Vector3d&forward,double blend,const std::optional<Eigen::Vector3d>&reference){
 if(input.empty())return {};std::vector<Eigen::Vector3d>upper,fore;for(const auto&f:input){upper.push_back(einsum_transposed(f.shoulder_rotation,f.elbow-f.shoulder));fore.push_back(einsum_transposed(f.elbow_rotation,f.wrist-f.elbow));}
 const Eigen::Vector3d d0=unit(median(upper)),n0=unit(d0.cross(forward)),d0f=reference?unit(median(fore)):d0;
 const Eigen::Vector3d ref=reference?unit(*reference):d0;const Eigen::Matrix3d rest=reference?frame(ref,ref.cross(forward)):frame(d0,n0);double (*volatile sin_fn)(double)=std::sin;const double k=sin_fn(blend*(std::numbers::pi/180.));std::vector<std::pair<Eigen::Matrix3d,Eigen::Matrix3d>>out;
 for(const auto&f:input){Eigen::Vector3d u=einsum(f.shoulder_rotation,d0),v=einsum(f.elbow_rotation,d0f),own=einsum(f.shoulder_rotation,n0),plane=u.cross(v);const double c=npdot(unit(plane),own),trust=std::clamp(std::abs(c)/.5,0.,1.);plane=npnorm(plane)*(trust*(c>0?1.:(c<0?-1.:0.))*unit(plane)+(1.-trust)*own);double alpha=std::clamp(1.-npnorm(plane)/k,0.,1.);Eigen::Vector3d hinge=plane+(k*(alpha*alpha))*own;out.emplace_back(mm(frame(u,hinge),rest.transpose()),mm(frame(v,hinge),rest.transpose()));}return out;
}
}
