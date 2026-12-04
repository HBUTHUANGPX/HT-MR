#pragma once
#include <Eigen/Core>
#include <utility>
#include <algorithm>
namespace htmr::emr {
inline std::pair<Eigen::Vector3d,Eigen::Vector3d> segment_closest_points(const Eigen::Vector3d&a0,const Eigen::Vector3d&a1,const Eigen::Vector3d&b0,const Eigen::Vector3d&b1,double eps=1e-12){
 const Eigen::Vector3d d1=a1-a0,d2=b1-b0,r=a0-b0;
 const double a=d1.dot(d1),e=d2.dot(d2),f=d2.dot(r),c=d1.dot(r),b=d1.dot(d2),denom=a*e-b*b;
 double s=denom>eps?std::clamp((b*f-c*e)/(denom>eps?denom:1.),0.,1.):0.;
 if(!(e>eps))s=std::clamp(-c/(a>eps?a:1.),0.,1.);if(!(a>eps))s=0.;
 const double t=e>eps?(b*s+f)/(e>eps?e:1.):0.;const double tc=std::clamp(t,0.,1.);
 if(t!=tc&&a>eps)s=std::clamp((tc*b-c)/(a>eps?a:1.),0.,1.);
 return {a0+s*d1,b0+tc*d2};
}
}
