#include "smoothing.hpp"
#include <iostream>
#include <iomanip>
int main(){int t,m;double dt,sp,sr;std::cin>>t>>m>>dt>>sp>>sr;Eigen::MatrixXd x(t,m*7);for(int i=0;i<t;++i)for(int j=0;j<m*7;++j)std::cin>>x(i,j);if(!std::cin)return 2;auto y=htmr::emr::smooth_poses(x,dt,sp,sr);std::cout<<std::setprecision(17);for(int i=0;i<t;++i){for(int j=0;j<m*7;++j)std::cout<<y(i,j)<<' ';std::cout<<'\n';}}
