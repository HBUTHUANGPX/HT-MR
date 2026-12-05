#include "hand_pair_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace htmr::emr {
namespace {
double dot3(const Eigen::Vector3d& a,const Eigen::Vector3d& b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
void validate(const HandCapsuleTrajectory& a,const HandCapsuleTrajectory& b){
 if(a.empty()||a.size()!=b.size())throw std::invalid_argument("hand pair: matching nonempty trajectories required");
 for(const auto* x:{&a,&b})for(const auto& fr:*x){
  if(fr.empty()||fr.size()!=x->front().size())throw std::invalid_argument("hand pair: consistent nonempty capsules required");
  for(const auto& c:fr)if(!c.p0.allFinite()||!c.p1.allFinite()||!std::isfinite(c.radius)||c.radius<0)throw std::invalid_argument("hand pair: invalid capsule");
 }
}
double gap(const DexterousOtherCapsule& a,const DexterousOtherCapsule& b){return hand_segment_distance(a.p0,a.p1,b.p0,b.p1)-a.radius-b.radius;}
}
double hand_segment_distance(const Eigen::Vector3d& p0,const Eigen::Vector3d& p1,const Eigen::Vector3d& q0,const Eigen::Vector3d& q1){
 const Eigen::Vector3d d1=p1-p0,d2=q1-q0,r=p0-q0;
 const double a=dot3(d1,d1),e=dot3(d2,d2),b=dot3(d1,d2),c=dot3(d1,r),f=dot3(d2,r);
 const double den=std::max(a*e-b*b,1e-18);
 double s=std::clamp((b*f-c*e)/den,0.,1.);
 const double t=std::clamp((b*s+f)/std::max(e,1e-18),0.,1.);
 s=std::clamp((b*t-c)/std::max(a,1e-18),0.,1.);
 const Eigen::Vector3d delta=((p0+d1*s)-q0)-d2*t;
 return std::sqrt(dot3(delta,delta));
}
Eigen::VectorXd hand_capsule_gap_mm(const HandCapsuleTrajectory& a,const HandCapsuleTrajectory& b){
 validate(a,b);Eigen::VectorXd out(a.size());
 for(size_t t=0;t<a.size();++t){double m=std::numeric_limits<double>::infinity();for(const auto& x:a[t])for(const auto& y:b[t])m=std::min(m,gap(x,y));out[t]=m*1000.;}return out;
}
HandCapsuleTrajectory hand_other_constraints(const HandCapsuleTrajectory& own,const HandCapsuleTrajectory& other,double margin){
 validate(own,other);if(!std::isfinite(margin)||margin<0)throw std::invalid_argument("hand pair: nonnegative finite margin required");
 auto out=other;
 for(size_t t=0;t<own.size();++t)for(size_t j=0;j<other[t].size();++j){
  double overlap=0.;for(const auto& a:own[t])overlap=std::max(overlap,std::max(-gap(a,other[t][j]),0.));
  out[t][j].radius=std::max(other[t][j].radius+.5e-3*margin-.5*overlap,0.);
 }return out;
}
std::vector<bool> hand_pair_window(const Eigen::VectorXd& gap,double margin,double slack,int pad){
 if(!gap.allFinite()||!std::isfinite(margin)||!std::isfinite(slack)||pad<0)throw std::invalid_argument("hand pair: invalid window parameters");
 std::vector<bool> out(gap.size());for(Eigen::Index t=0;t<gap.size();++t)if(gap[t]<margin+slack)
  for(Eigen::Index k=std::max<Eigen::Index>(0,t-pad);k<=t;++k)out[k]=true;
 return out;
}
}
