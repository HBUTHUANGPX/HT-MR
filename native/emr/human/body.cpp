#include "body.hpp"
#include <stdexcept>
#include <cmath>
#include <limits>
namespace htmr::emr {
void HumanMotion::validate()const{auto n=joint_names.size();if(!n||positions.size()%n||rotations.size()!=positions.size()||parents.size()!=n||rest_positions.size()!=n)throw std::invalid_argument("human positions / rotations / rest / parents do not match joints");}
std::size_t HumanMotion::num_frames()const{validate();return positions.size()/joint_names.size();}
int HumanMotion::index(const std::string&name)const{for(int i=static_cast<int>(joint_names.size())-1;i>=0;--i)if(joint_names[i]==name)return i;throw std::out_of_range(human_model+" motion has no joint "+name);}
Eigen::Vector3d HumanMotion::rest_point(const std::vector<std::string>&names)const{Eigen::Vector3d p=Eigen::Vector3d::Zero();for(auto&name:names)p+=rest_positions.at(index(name));return names.empty()?Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()):Eigen::Vector3d(p/static_cast<double>(names.size()));}
double HumanMotion::rest_height(const std::string&name)const{return rest_positions.at(index(name)).dot(rest_up)-rest_ground;}
HumanMotion HumanMotion::slice(int start,std::optional<int>stop,int step)const{if(!step)throw std::invalid_argument("slice step cannot be zero");auto out=*this;out.positions.clear();out.rotations.clear();int n=static_cast<int>(num_frames());int end=stop.value_or(step>0?n:-1);int begin=start;if(begin<0)begin+=n;if(stop&&end<0)end+=n;if(step>0){begin=std::max(0,std::min(begin,n));end=std::max(0,std::min(end,n));}else{begin=std::max(-1,std::min(begin,n-1));end=std::max(-1,std::min(end,n-1));}for(int t=begin;step>0?t<end:t>end;t+=step){auto first=t*joint_names.size();out.positions.insert(out.positions.end(),positions.begin()+first,positions.begin()+first+joint_names.size());out.rotations.insert(out.rotations.end(),rotations.begin()+first,rotations.begin()+first+joint_names.size());}out.fps=fps/step;auto frames=umr::Value::array();for(int x:{start,stop.value_or(n),step})frames.items.push_back(umr::Value::integer(std::to_string(x)));out.meta.set("frames",frames);return out;}
HumanMotion HumanMotion::resample(double target)const{double stride=fps/target;double rounded=std::nearbyint(stride);if(!std::isfinite(stride)||std::abs(stride-rounded)>1e-6||rounded<1||rounded>std::numeric_limits<int>::max())throw std::invalid_argument("cannot subsample by an integer stride");return rounded==1?*this:slice(0,{},static_cast<int>(rounded));}
}
