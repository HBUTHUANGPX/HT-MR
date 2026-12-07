#include "hand_postprocess.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("original output-filter fixture required");
 std::ifstream in(argv[1]);std::string magic;int count;
 in>>magic>>count;if(magic!="HTPOF001"||count!=2)throw std::runtime_error("fixture header");
 size_t values=0;
 for(int c=0;c<count;++c){
  int t,n,enabled;HandFilterOptions options;in>>t>>n>>enabled>>options.window>>options.order;options.enabled=enabled;
  Eigen::MatrixXd q(t,n),expected(t,n);Eigen::VectorXd lo(n-6),hi(n-6);
  for(int i=0;i<t;++i)for(int j=0;j<n;++j)in>>q(i,j);
  for(auto& x:lo)in>>x;for(auto& x:hi)in>>x;
  for(int i=0;i<t;++i)for(int j=0;j<n;++j)in>>expected(i,j);
  if(!in)throw std::runtime_error("truncated fixture");
  const auto actual=filter_hand_trajectory(q,lo,hi,options);
  for(int i=0;i<t;++i)for(int j=0;j<n;++j){++values;
   if(std::memcmp(&actual(i,j),&expected(i,j),sizeof(double)))
    throw std::runtime_error("output filter mismatch case "+std::to_string(c)+" row "+std::to_string(i)+" column "+std::to_string(j));}
 }
 in>>std::ws;if(in.peek()!=EOF)throw std::runtime_error("trailing fixture");
 std::cout<<values<<" original output filter values byte exact\n";
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
