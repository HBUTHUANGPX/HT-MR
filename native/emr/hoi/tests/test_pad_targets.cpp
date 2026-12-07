#include "pad_targets.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{if(argc!=2)throw std::runtime_error("fixture");std::ifstream f(argv[1]);int T,P,H,B;f>>T>>P>>H>>B;std::vector<int>owner(P);for(int&i:owner)f>>i;
 std::vector<Matrix>eq(P,Matrix(H,4));for(auto&m:eq)for(int i=0;i<H;++i)for(int j=0;j<4;++j)f>>m(i,j);
 std::vector<std::vector<Pose>>poses(B,std::vector<Pose>(T));for(int t=0;t<T;++t)for(int b=0;b<B;++b)for(int i=0;i<4;++i)for(int j=0;j<4;++j)f>>poses[b][t](i,j);
 auto out=hoi_world_planes(eq,owner,poses);size_t total=0,bad=0;for(auto&frame:out)for(auto&m:frame)for(int i=0;i<H;++i)for(int j=0;j<4;++j){double expected;f>>expected;++total;if(std::bit_cast<uint64_t>(expected)!=std::bit_cast<uint64_t>(m(i,j))){if(bad<6)std::cerr<<total<<' '<<std::hexfloat<<m(i,j)<<' '<<expected<<'\n';++bad;}}
 if(!f)throw std::runtime_error("truncated fixture");std::cout<<"world planes exact="<<total-bad<<'/'<<total<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
