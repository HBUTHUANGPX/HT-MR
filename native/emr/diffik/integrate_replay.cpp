#include "step.hpp"
#include <iostream>
#include <iomanip>
int main(){int n;double dt;std::cout<<std::setprecision(17);while(std::cin>>n>>dt){if(n<7)return 2;Eigen::VectorXd q(n),v(n-1);for(auto&x:q)std::cin>>x;for(auto&x:v)std::cin>>x;if(!std::cin)return 2;auto out=htmr::emr::integrate_quaternion_base(q,v,dt);for(double x:out)std::cout<<x<<' ';std::cout<<'\n';}}
