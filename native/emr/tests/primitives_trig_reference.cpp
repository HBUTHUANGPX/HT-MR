#include "htmr/emr/math.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: primitives-trig-reference fixture");
 std::ifstream f(argv[1]);if(!f)throw std::runtime_error("cannot open trig fixture");
 std::size_t count=0,bad=0;double x,s,c;
 while(f>>x){if(!(f>>s>>c))throw std::runtime_error("truncated trig record");
  const double got[]={htmr::emr::primitive_sin(x),htmr::emr::primitive_cos(x)},expected[]={s,c};
  for(int k=0;k<2;++k){++count;auto a=std::bit_cast<std::uint64_t>(got[k]),b=std::bit_cast<std::uint64_t>(expected[k]);
   if(a!=b){if(bad<8)std::cerr<<(k?"cos":"sin")<<" row="<<(count-1)/2<<" x="<<std::hexfloat<<x<<" got="<<got[k]<<" expected="<<expected[k]<<std::defaultfloat<<'\n';++bad;}}
 }
 if(!f.eof()||!count)throw std::runtime_error("invalid or empty trig fixture");
 std::cout<<"trig values="<<count<<" mismatches="<<bad<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
