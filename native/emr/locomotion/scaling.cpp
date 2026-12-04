#include "scaling.hpp"
#include <limits>
namespace htmr::emr {
namespace {
double mean_chain(const HumanMotion&m,const std::vector<HumanChain>&chains){double total=0.;for(const auto&chain:chains){double length=0.;for(std::size_t i=1;i<chain.size();++i)length+=(m.rest_point(chain[i])-m.rest_point(chain[i-1])).norm();total+=length;}return total/static_cast<double>(chains.size());}
}
ClipParams clip_params(const HumanMotion&m,double robot_leg,double robot_upper,double robot_ankle_height,const std::vector<HumanChain>&leg,const std::vector<HumanChain>&upper,const std::vector<std::string>&ankles){double l=mean_chain(m,leg),u=mean_chain(m,upper),a=0.;for(auto&name:ankles)a+=m.rest_height(name);a/=static_cast<double>(ankles.size());double s=(robot_leg+robot_upper)/(l+u);return {{s,s,s*(a+m.floor_z)-robot_ankle_height},l,u,a};}
}
