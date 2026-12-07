#include "scaling.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;HumanMotion m;m.joint_names={"hip","ankle","head"};m.rest_positions={{0,1,0},{0,.1,0},{0,2,0}};m.rest_ground=0.;m.floor_z=.2;auto p=clip_params(m,.9,1.,.05,{{{"hip"},{"ankle"}}},{{{"hip"},{"head"}}},{"ankle"});if(p.scale.leg!=1.||p.scale.upper!=1.||p.human_leg!=.9||p.human_upper!=1.||p.human_ankle!=.1||p.scale.drop!=(.1+.2)-.05)throw std::runtime_error("uniform clip scaling");}
