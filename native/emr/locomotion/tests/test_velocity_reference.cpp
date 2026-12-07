#include "smooth_step.hpp"
#include <fstream>
#include <cstring>
#include <iostream>
int main(int argc,char**argv){
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);if(!f)return 2;
 size_t different=0,values=0;
 auto read=[&](){double v;if(!f.read(reinterpret_cast<char*>(&v),8))throw std::runtime_error("truncated fixture");return v;};
 for(int c=0;c<100;++c){
  htmr::emr::Qp qp;qp.P.resize(35,35);qp.c.resize(35);Eigen::VectorXd weight(35),reference(35);
  for(int i=0;i<35;++i)for(int j=0;j<35;++j)qp.P(i,j)=read();
  for(auto&v:qp.c)v=read();for(auto&v:weight)v=read();for(auto&v:reference)v=read();
  htmr::emr::add_velocity_reference(qp,weight,reference);
  auto check=[&](double v){double expected=read();++values;if(std::memcmp(&v,&expected,8))++different;};
  for(int i=0;i<35;++i)for(int j=0;j<35;++j)check(qp.P(i,j));for(auto v:qp.c)check(v);
 }
 std::cout<<values<<" values, "<<different<<" different\n";return different||f.peek()!=EOF?1:0;
}
