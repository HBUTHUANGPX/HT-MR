#include "contacts.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){FootTrack track(5,std::vector<Eigen::Vector3d>(1,Eigen::Vector3d::Zero()));auto c=foot_contacts(track,track,30,5,.05,.45);for(const auto&r:c)if(!r[0])throw std::runtime_error("stationary contact");Eigen::MatrixXd xy(5,2);xy<<0,0,1,0,2,0,3,0,4,0;auto held=stance_targets(xy,{false,true,true,true,false},1,0,0);if(held(1,0)!=2||held(2,0)!=2||held(3,0)!=2||held(0,0)!=0||held(4,0)!=4)throw std::runtime_error("stance anchor");auto untouched=stance_targets(xy,{false,false,false,false,false},1,8,5);if(untouched!=xy)throw std::runtime_error("swing altered");}
