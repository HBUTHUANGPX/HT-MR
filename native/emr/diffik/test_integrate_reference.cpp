#include "step.hpp"
#include <fstream>
#include <iostream>
#include <cstring>
int main(int argc,char**argv){
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);if(!f)return 2;
 double row[108];size_t cases=0,different=0;
 while(f.read(reinterpret_cast<char*>(row),sizeof(row))){
  Eigen::Map<Eigen::VectorXd> q(row,36),v(row+36,35);
  auto actual=htmr::emr::integrate_quaternion_base(q,v,row[71]);++cases;
  for(int k=0;k<36;++k)if(std::memcmp(&actual[k],row+72+k,8)){
   if(++different<=8)std::cerr<<"case="<<cases-1<<" column="<<k<<'\n';
  }
 }
 std::cout<<cases*36<<" values, "<<different<<" different\n";
 return cases==1000 && f.gcount()==0 && !different ? 0:1;
}
