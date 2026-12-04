#include "smoothing.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){Eigen::MatrixXd q=Eigen::MatrixXd::Zero(9,7);for(int i=0;i<9;++i){q(i,0)=i;q(i,3)=i%2?-1.:1.;}auto unchanged=smooth_poses(q,1.,0,0);if(unchanged!=q)throw std::runtime_error("disabled smoothing");auto s=smooth_poses(q,1.,0,1.);for(int i=0;i<9;++i)if(s(i,0)!=i||s(i,3)!=1.||s.row(i).tail(3).norm()!=0.)throw std::runtime_error("quaternion continuity");}
