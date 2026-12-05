#include "pad_targets.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("fixture");std::ifstream f(argv[1]);int T,N,nr;f>>T>>N>>nr;
 std::vector<std::vector<Vec3>>local(T,std::vector<Vec3>(N));for(auto&row:local)for(auto&p:row)for(int k=0;k<3;++k)f>>p[k];std::vector<double>radii(N);for(double&r:radii)f>>r;
 std::array<std::vector<Pose>,2>palms;for(auto&p:palms)p.resize(T);for(int t=0;t<T;++t)for(int sd=0;sd<2;++sd)for(int i=0;i<4;++i)for(int j=0;j<4;++j)f>>palms[sd][t](i,j);
 Matrix contact(T,2),blend(T,2);for(Matrix*p:{&contact,&blend})for(int t=0;t<T;++t)for(int j=0;j<2;++j)f>>(*p)(t,j);
 HoiWorldPlanes planes(T,std::vector<Matrix>(1,Matrix(6,4)));for(auto&row:planes)for(auto&p:row)for(int i=0;i<6;++i)for(int j=0;j<4;++j)f>>p(i,j);
 auto result=select_hoi_pads(local,radii,nr,palms,contact,blend,planes);size_t total=0,bad=0;auto check=[&](double x){double expected;f>>expected;++total;if(std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(expected)){if(bad<8)std::cerr<<total<<' '<<std::hexfloat<<x<<' '<<expected<<'\n';++bad;}};
 for(auto i:result.sphere_indices)check(i);for(auto&row:result.palm_local)for(auto&p:row)for(int k=0;k<3;++k)check(p[k]);for(int t=0;t<T;++t)for(int j=0;j<result.weights.cols();++j)check(result.weights(t,j));if(!f)throw std::runtime_error("truncated fixture");std::cout<<"pad selection exact="<<total-bad<<'/'<<total<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
