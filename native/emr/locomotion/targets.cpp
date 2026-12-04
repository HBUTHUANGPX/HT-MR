#include "targets.hpp"
#include <stdexcept>
#include <cmath>
namespace htmr::emr {
std::vector<HumanPose> targets(const std::vector<HumanPose>&poses,const std::vector<TargetSpec>&spec,const std::vector<int>&hips,const Eigen::Vector3d&root_offset,const ScaleParams&s){
 if(poses.size()<spec.size()||hips.empty())throw std::invalid_argument("target pose/hip dimensions");Eigen::Vector3d center=Eigen::Vector3d::Zero();for(auto i:hips)center+=poses.at(i).position;center/=static_cast<double>(hips.size());std::vector<HumanPose>out;
 for(std::size_t i=0;i<spec.size();++i){HumanPose t;for(int a=0;a<3;++a)for(int b=0;b<3;++b){double sum=0.;for(int k=0;k<3;++k)sum=std::fma(poses[i].rotation(a,k),spec[i].rotation_offset(k,b),sum);t.rotation(a,b)=sum;}for(int k=0;k<3;++k)t.position[k]=std::fma(s.upper,poses[i].position[k]-center[k],s.leg*center[k]);
 if(spec[i].mode==PositionMode::Root){Eigen::Vector3d offset=t.rotation*root_offset;for(int k=0;k<3;++k)t.position[k]=std::fma(s.leg,center[k],offset[k]);}
 if(spec[i].mode==PositionMode::Leg)t.position=s.leg*poses[i].position;
 t.position-=Eigen::Vector3d(0,0,s.drop);out.push_back(t);}return out;
}
}
