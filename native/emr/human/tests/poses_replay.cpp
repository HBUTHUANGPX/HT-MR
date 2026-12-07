#include "poses.hpp"
#include <iostream>
#include <iomanip>
int main(){std::cout<<std::setprecision(17);Eigen::Matrix3d R;while(std::cin>>R(0,0)){for(int i=1;i<9;++i)std::cin>>R(i/3,i%3);auto q=htmr::emr::scipy_orthogonal_quaternion(R);for(double v:q)std::cout<<v<<' ';std::cout<<'\n';}}
