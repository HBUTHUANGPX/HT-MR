#include "activity.hpp"
#include <stdexcept>
#include <fstream>
#include <cstring>
#include <iostream>
int main(int argc,char**argv){Eigen::VectorXd h(2),previous(3);h<<.005,-.001;previous<<1.,0.,.5;Eigen::MatrixXd mask(2,3);mask<<1,0,0,0,1,0;auto a=htmr::emr::local_collision_activity(h,mask,previous,.01,.8);if(a[0]!=.8||a[1]!=1.||a[2]!=.4)throw std::runtime_error("per-coordinate proximity and decay");
 if(argc==2){std::ifstream f(argv[1],std::ios::binary);if(!f)return 2;double pair[2];size_t count=0,different=0;
  while(f.read(reinterpret_cast<char*>(pair),sizeof(pair))){auto actual=htmr::emr::local_collision_activity(Eigen::VectorXd::Constant(1,pair[0]),Eigen::MatrixXd::Ones(1,1),Eigen::VectorXd::Zero(1),.01,.85);++count;if(std::memcmp(&actual[0],&pair[1],8))++different;}
  std::cout<<count<<" values, "<<different<<" different\n";return count==10000&&f.gcount()==0&&!different?0:1;
 }
}
