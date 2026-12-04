#include "activity.hpp"
#include <stdexcept>
int main(){Eigen::VectorXd h(2),previous(3);h<<.005,-.001;previous<<1.,0.,.5;Eigen::MatrixXd mask(2,3);mask<<1,0,0,0,1,0;auto a=htmr::emr::local_collision_activity(h,mask,previous,.01,.8);if(a[0]!=.8||a[1]!=1.||a[2]!=.4)throw std::runtime_error("per-coordinate proximity and decay");}
