#pragma once
#include "body.hpp"
#include "targets.hpp"
namespace htmr::emr {
using HumanChain=std::vector<std::vector<std::string>>;
struct ClipParams {ScaleParams scale;double human_leg,human_upper,human_ankle;};
ClipParams clip_params(const HumanMotion&,double robot_leg,double robot_upper,double robot_ankle_height,const std::vector<HumanChain>&leg,const std::vector<HumanChain>&upper,const std::vector<std::string>&ankles);
}
