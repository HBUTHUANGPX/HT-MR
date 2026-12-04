#include "robot.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
// Plain-text checkpoint runner. Input: joint_count names..., nq q..., then
// count and repeated link local_x local_y local_z. Output: 4x4 transforms and 6xnv Jacobians.
int main(int argc,char** argv) {
 try {if(argc!=2)throw std::runtime_error("usage: htmr-emr-kinematics-replay MODEL.urdf < checkpoint.txt");
 int n;std::cin>>n;std::vector<std::string> names(n);for(auto& x:names)std::cin>>x;auto r=htmr::emr::RobotKinematics::from_urdf(argv[1],names);
 int nq;std::cin>>nq;Eigen::VectorXd q(nq);for(auto& x:q)std::cin>>x;auto p=r.forward(q);int count;std::cin>>count;
 std::cout<<std::setprecision(17);for(int k=0;k<count;++k){std::string link;Eigen::Vector3d local;std::cin>>link>>local[0]>>local[1]>>local[2];auto T=r.frame(p,link);auto J=r.jacobian(p,link,local);
 for(int i=0;i<4;++i)for(int j=0;j<4;++j)std::cout<<T(i,j)<<' ';for(int i=0;i<6;++i)for(int j=0;j<r.nv();++j)std::cout<<J(i,j)<<' ';std::cout<<'\n';}
 if(!std::cin)throw std::runtime_error("incomplete checkpoint input");
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
