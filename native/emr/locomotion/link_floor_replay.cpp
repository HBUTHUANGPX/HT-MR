#include "link_floor.hpp"
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: link-floor-replay robot.urdf");
 int n;std::cin>>n;std::vector<std::string> names(n);for(auto&s:names)std::cin>>s;
 auto robot=htmr::emr::RobotKinematics::from_urdf(argv[1],names);
 Eigen::VectorXd q(robot.nq());for(auto&v:q)std::cin>>v;
 int count,k;double gain,penalty,margin;std::cin>>count>>k>>gain>>penalty>>margin;
 std::vector<htmr::emr::LinkFloorPoints> links(count);
 for(auto&link:links){int m;std::cin>>link.link>>m;link.points.resize(m);for(auto&p:link.points)std::cin>>p[0]>>p[1]>>p[2];}
 if(!std::cin)throw std::runtime_error("truncated input");
 auto result=htmr::emr::link_point_floor(robot,robot.forward(q),links,k,gain,penalty,margin);
 std::cout<<std::setprecision(17);
 for(const auto&indices:result.selected)for(int i:indices)std::cout<<i<<' ';std::cout<<'\n';
 for(int i=0;i<result.rows.G.rows();++i){for(int j=0;j<robot.nv();++j)std::cout<<result.rows.G(i,j)<<' ';std::cout<<result.rows.h[i]<<'\n';}
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
