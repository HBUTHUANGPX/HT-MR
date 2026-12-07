#include "hand_sequence.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(){try{
 Eigen::VectorXd q=Eigen::VectorXd::Zero(9);q.head<3>()<<.1,.2,.3;q.segment<3>(3)<<.2,-.5,.7;q.tail<3>()<<1,2,3;
 auto x=dexterous_card_to_x(q);if(x.size()!=10)throw std::runtime_error("CARD quaternion conversion missing");
 auto r=dexterous_x_to_card(x);if((r-q).cwiseAbs().maxCoeff()>3e-16)throw std::runtime_error("CARD round trip");
 x.segment<4>(3)*=-1;r=dexterous_x_to_card(x);if((r-q).cwiseAbs().maxCoeff()>3e-16)throw std::runtime_error("principal sign chart");
 q.segment<3>(3)<<1e-10,2e-10,3e-10;x=dexterous_card_to_x(q);r=dexterous_x_to_card(x);if((r-q).cwiseAbs().maxCoeff()>1e-25)throw std::runtime_error("small source branches");
 std::cout<<"native hand chart conversion tests passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
