#include "htmr/emr/math.hpp"
#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
int main(int argc,char**argv){
 if(argc!=2)return 2;
 std::ifstream f(argv[1],std::ios::binary); if(!f)return 2;
 double x,expected;size_t count=0,different=0;
 while(f.read(reinterpret_cast<char*>(&x),sizeof(x))){
  if(!f.read(reinterpret_cast<char*>(&expected),sizeof(expected)))return 2;
  const double actual=htmr::emr::xla_exp(x);++count;
  if(!(std::isnan(actual)&&std::isnan(expected)) && std::bit_cast<uint64_t>(actual)!=std::bit_cast<uint64_t>(expected)){
   if(++different<=8)std::cerr<<std::hexfloat<<x<<" actual="<<actual<<" expected="<<expected<<'\n';
  }
 }
 std::cout<<count<<" values, "<<different<<" different\n";
 return count && !different ? 0:1;
}
