#include "surface_integration.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: surface-integration original-reference");
 std::ifstream in(argv[1],std::ios::binary);
 auto read=[&](void*p,std::size_t n){in.read(static_cast<char*>(p),n);if(!in)throw std::runtime_error("truncated integration reference");};
 char magic[8];read(magic,8);if(std::string(magic,8)!="HTSI0001")throw std::runtime_error("integration magic");
 uint32_t count;read(&count,4);if(!count)throw std::runtime_error("empty integration reference");
 std::size_t different=0;
 for(uint32_t i=0;i<count;++i){
  Eigen::VectorXd x(29),v(28),expected(29);read(x.data(),29*8);read(v.data(),28*8);read(expected.data(),29*8);
  auto actual=htmr::emr::surface_detail::integrate_surface_configuration(x,v);
  for(int j=0;j<29;++j)if(std::bit_cast<uint64_t>(actual[j])!=std::bit_cast<uint64_t>(expected[j])){++different;std::cerr<<"case="<<i<<" coordinate="<<j<<'\n';}
 }
 std::cout<<"integration cases="<<count<<" values="<<count*29<<" bit_differences="<<different<<'\n';return different?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
