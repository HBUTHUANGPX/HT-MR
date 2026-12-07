#include "step.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

template<class T> T read(std::istream& input){
 T value;input.read(reinterpret_cast<char*>(&value),sizeof(value));
 if(!input)throw std::runtime_error("truncated scan fixture");return value;
}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;
 std::ifstream input(argv[1],std::ios::binary);
 char magic[8];input.read(magic,8);
 if(!input||std::string(magic,8)!="HTMRSCN1"||read<uint32_t>(input)!=1)
  throw std::runtime_error("invalid scan fixture header");
 const auto count=read<uint32_t>(input);
 if(count!=24||read<uint32_t>(input)!=36||read<uint32_t>(input)!=35||read<uint32_t>(input)!=944||read<uint32_t>(input)!=0)
  throw std::runtime_error("invalid scan fixture dimensions");
 size_t values=0,different=0,init_different=0;
 const auto bits=[](double x){return std::bit_cast<uint64_t>(x);};
 for(uint32_t n=0;n<count;++n){
  const auto frame=read<uint32_t>(input),sub=read<uint32_t>(input),context=read<uint32_t>(input),flags=read<uint32_t>(input);
  if((frame<1||frame>5)&&frame!=274)
   throw std::runtime_error("invalid scan fixture frame");
  if(sub>1||(context!=1&&context!=2)||flags!=(context==1?3u:1u))
   throw std::runtime_error("invalid scan fixture record");
  Eigen::VectorXd q(36),v(35),expected(36);
  for(auto&x:q)x=read<double>(input);for(auto&x:v)x=read<double>(input);
  const double dt=read<double>(input);
  for(auto&x:expected)x=read<double>(input);
  for(int k=0;k<4;++k)(void)read<double>(input); // raw quaternion is provenance only
  Eigen::Vector4d fk;for(auto&x:fk)x=read<double>(input);
  const auto scan=htmr::emr::integrate_quaternion_base_scan_context(q,v,dt);
  const auto init=htmr::emr::integrate_quaternion_base_context(q,v,dt);
  for(int k=0;k<36;++k){++values;different+=bits(scan.q[k])!=bits(expected[k]);init_different+=bits(init.q[k])!=bits(expected[k]);}
  if(flags&2)for(int k=0;k<4;++k){++values;different+=bits(scan.fk_quaternion[k])!=bits(fk[k]);}
 }
 if(input.peek()!=std::char_traits<char>::eof())throw std::runtime_error("trailing scan fixture data");
 if(!init_different)throw std::runtime_error("fixture does not distinguish initialization from scan");
 std::cout<<"scan values="<<values<<" different="<<different<<" initialization_counterexamples="<<init_different<<'\n';
 return different?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
