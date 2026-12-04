#include "schedule.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;
 Eigen::MatrixXd q=Eigen::MatrixXd::Zero(5,8);q.col(0)<<0.,.01,.04,.04,.14;
 auto cap=dexterous_follow_cap(q,.02,2.);if(cap[0]!=.02||cap[1]!=.02||cap[3]!=.02||cap[4]!=2.*(.14-.04))throw std::runtime_error("follow cap");
 auto prior=dexterous_prior_scale(q,.02,.5,1.5);if(prior[0]!=0.||prior[1]!=0.||prior[3]!=0.||prior[4]!=1.)throw std::runtime_error("prior ramp");
 Eigen::ArrayXX<bool> active=Eigen::ArrayXX<bool>::Constant(9,2,false);active(2,0)=true;active(6,1)=true;
 auto free=dexterous_free_weight(active,4);double expected[]={.5,.25,0.,.25,.5,.25,0.,.25,.5};for(int t=0;t<9;++t)if(free[t]!=expected[t])throw std::runtime_error("nearest contact distance");
 active.setConstant(false);if(!dexterous_free_weight(active,0).isOnes())throw std::runtime_error("no contacts");
 for(auto [n,b]:{std::pair{0,16},{16,16},{17,24},{25,32},{33,48},{65,96},{97,128}})if(dexterous_plane_bucket(n)!=b)throw std::runtime_error("plane bucket");
 auto weights=dexterous_contact_joint_weight(9,3,2.);if(weights.rows()!=9||weights.cols()!=3||!weights.isConstant(2.))throw std::runtime_error("contact prior applies all frames");
}
