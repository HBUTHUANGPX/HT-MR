#include "schedule.hpp"
#include <iostream>
#include <iomanip>
int main(){using namespace htmr::emr;int T,F;double cap,lo,hi,follow;int ramp;if(!(std::cin>>T>>F>>cap>>lo>>hi>>follow>>ramp)||T<1||F<1)return 2;Eigen::MatrixXd q(T,3);Eigen::ArrayXX<bool>a(T,F);for(int t=0;t<T;++t)for(int j=0;j<3;++j)std::cin>>q(t,j);for(int t=0;t<T;++t)for(int j=0;j<F;++j){int v;std::cin>>v;a(t,j)=v;}if(!std::cin)return 2;std::cout<<std::setprecision(17);for(auto x:{dexterous_prior_scale(q,cap,lo,hi),dexterous_follow_cap(q,cap,follow),dexterous_free_weight(a,ramp)}){for(double v:x)std::cout<<v<<' ';std::cout<<'\n';}}
