#include "poses.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;HumanMotion m;m.joint_names={"a","b"};m.parents={-1,0};m.rest_positions={{0,0,0},{0,1,0}};m.positions={{1,2,3},{4,5,6}};m.rotations={Eigen::Matrix3d::Identity(),Eigen::Matrix3d::Identity()};auto p=human_poses(m,{"b","a"},{"a",std::nullopt});if(p.rows()!=1||p.cols()!=14||p(0,0)!=4.||p(0,3)!=1.||p(0,7)!=1.)throw std::runtime_error("pose ordering");
#ifdef HTMR_EMR_NUMPY_LAPACK
 auto projected=scipy_orthogonal_quaternion(2.*Eigen::Matrix3d::Identity());
 if(projected!=Eigen::Vector4d(1.,0.,0.,0.))throw std::runtime_error("scaled identity projection");
#else
 bool unavailable=false;try{scipy_orthogonal_quaternion(2.*Eigen::Matrix3d::Identity());}catch(const std::invalid_argument&){unavailable=true;}
 if(!unavailable)throw std::runtime_error("unpinned projection silently accepted");
#endif
 bool threw=false;try{scipy_orthogonal_quaternion(-Eigen::Matrix3d::Identity());}catch(const std::invalid_argument&){threw=true;}if(!threw)throw std::runtime_error("improper matrix silently accepted");}
