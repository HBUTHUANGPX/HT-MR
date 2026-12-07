#include "arms.hpp"
#include <iostream>
#include <iomanip>
int main(){int n;std::cin>>n;std::vector<htmr::emr::ArmFrame>a(n);for(auto&f:a){for(auto*m:{&f.shoulder_rotation,&f.elbow_rotation})for(int i=0;i<3;++i)for(int j=0;j<3;++j)std::cin>>(*m)(i,j);for(auto*p:{&f.shoulder,&f.elbow,&f.wrist})for(auto&x:*p)std::cin>>x;}if(!std::cin)return 2;auto out=htmr::emr::bone_arm_rotations(a);std::cout<<std::setprecision(17);for(auto&[u,v]:out){for(auto*m:{&u,&v})for(int i=0;i<3;++i)for(int j=0;j<3;++j)std::cout<<(*m)(i,j)<<' ';std::cout<<'\n';}}
