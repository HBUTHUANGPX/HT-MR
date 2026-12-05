#include "poses.hpp"
#include "scipy_math.hpp"
#include "matrix_projection.hpp"
#include <Eigen/LU>
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
Eigen::Vector4d scipy_orthogonal_quaternion(const Eigen::Matrix3d&input){
 Eigen::Matrix3d r=input;
 if(r.determinant()<=0.)throw std::invalid_argument("Non-positive determinant in rotation matrix");
 const Eigen::Matrix3d gram=r*r.transpose();bool orthogonal=true;for(int i=0;i<3;++i)for(int j=0;j<3;++j){double expected=i==j?1.:0.;if(std::abs(gram(i,j)-expected)>1e-12+1e-5*std::abs(expected))orthogonal=false;}
 if(!orthogonal)r=detail::project_rotation(r);
 double decision[4]={r(0,0),r(1,1),r(2,2),(r(0,0)+r(1,1))+r(2,2)};int choice=0;for(int i=1;i<4;++i)if(decision[i]>decision[choice])choice=i;
 double q[4];if(choice!=3){int i=choice,j=(i+1)%3,k=(j+1)%3;q[i]=(1.-decision[3])+2.*r(i,i);q[j]=r(j,i)+r(i,j);q[k]=r(k,i)+r(i,k);q[3]=r(k,j)-r(j,k);}else{q[0]=r(2,1)-r(1,2);q[1]=r(0,2)-r(2,0);q[2]=r(1,0)-r(0,1);q[3]=1.+decision[3];}
 double norm=detail::scipy_norm4(q[0],q[1],q[2],q[3]);for(auto&v:q)v/=norm;return {q[3],q[0],q[1],q[2]};
}
Eigen::MatrixXd human_poses(const HumanMotion&m,const std::vector<std::string>&names,const std::vector<std::optional<std::string>>& rotations){
 if(!rotations.empty()&&rotations.size()!=names.size())throw std::invalid_argument("pose rotation names length");
 Eigen::MatrixXd out(m.num_frames(),names.size()*7);for(std::size_t j=0;j<names.size();++j){int p=m.index(names[j]),r=m.index(rotations.empty()||!rotations[j]?names[j]:*rotations[j]);for(std::size_t t=0;t<m.num_frames();++t){out.block<1,3>(t,j*7)=m.positions[t*m.joint_names.size()+p].transpose();out.block<1,4>(t,j*7+3)=scipy_orthogonal_quaternion(m.rotations[t*m.joint_names.size()+r]).transpose();}}return out;
}
}
