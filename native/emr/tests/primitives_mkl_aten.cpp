#include <ATen/ATen.h>
#include <ATen/Parallel.h>
#include "htmr/emr/primitives.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <dlfcn.h>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <vector>
std::vector<at::Tensor> baseline(){auto a=at::arange(300,at::kDouble).reshape({3,10,10})/71.;auto b=at::arange(300,at::kDouble).reshape({3,10,10})/93.;auto x=at::arange(12002,at::kDouble)/319.;return {at::sin(x),at::cos(x),at::bmm(a,b),at::matmul(a[0],b[0])};}
int main(int argc,char**argv){try{
 if(argc!=2 && argc!=3)throw std::runtime_error("fixture directory required");
 int nt=at::get_num_threads(),ni=at::get_num_interop_threads();
 if(argc==3 && nt!=16)throw std::runtime_error("explicit gate requires 16 ATen threads");
 auto before=baseline();
 auto host=dlsym(RTLD_DEFAULT,"vmdSin");Dl_info info{};if(!host||!dladdr(host,&info)||!strstr(info.dli_fname,"libtorch_cpu"))throw std::runtime_error("Torch host provider not Torch");
 std::cout<<"host provider="<<info.dli_fname<<'\n';
 std::vector<std::thread> ts;for(int i=0;i<8;i++)ts.emplace_back([]{(void)htmr::emr::primitive_sin(.731);});for(auto&t:ts)t.join();
 std::size_t bad=0,n=0;auto cmp=[&](double a,double b){++n;bad+=std::bit_cast<std::uint64_t>(a)!=std::bit_cast<std::uint64_t>(b);};
 std::ifstream f(std::string(argv[1])+"/rotations.txt");htmr::emr::Vec3 w;double v;
 while(f>>w[0]>>w[1]>>w[2]){auto m=htmr::emr::axis_angle_to_matrix(w);auto q=htmr::emr::matrix_to_quaternion(m);auto a=htmr::emr::matrix_to_axis_angle(m);for(auto x:m){f>>v;cmp(x,v);}for(auto x:q){f>>v;cmp(x,v);}for(auto x:a){f>>v;cmp(x,v);}}
 std::ifstream g(std::string(argv[1])+"/trig.txt");double x,s,c;while(g>>x>>s>>c){cmp(htmr::emr::primitive_sin(x),s);cmp(htmr::emr::primitive_cos(x),c);}
 // Check the first parallel results against explicit HA scalar calls from the
 // original Torch provider, not just against another possibly drifting vector.
 using Vml=void(*)(int,const double*,double*,long long);
 auto inputs=at::arange(12002,at::kDouble)/319.;
 for(int k=0;k<2;++k){
  auto fn=reinterpret_cast<Vml>(dlsym(RTLD_DEFAULT,k==0?"vmdSin":"vmdCos"));
  if(!fn)throw std::runtime_error("missing Torch VML reference");
  for(int i=0;i<12002;++i){double x=inputs.data_ptr<double>()[i],expected;fn(1,&x,&expected,0x140102);
   if(std::bit_cast<std::uint64_t>(before[k].data_ptr<double>()[i])!=std::bit_cast<std::uint64_t>(expected))
    throw std::runtime_error("first parallel ATen result differs from HA at operation="+std::to_string(k)+" index="+std::to_string(i));
  }
 }
 auto after=baseline();for(int k=0;k<4;k++){auto bytes=before[k].numel()*sizeof(double);if(std::memcmp(before[k].data_ptr(),after[k].data_ptr(),bytes))throw std::runtime_error("ATen outputs changed");}
 if(nt!=at::get_num_threads()||ni!=at::get_num_interop_threads()||host!=dlsym(RTLD_DEFAULT,"vmdSin"))throw std::runtime_error("host state changed");
 std::cout<<"native exact values="<<n<<" mismatches="<<bad<<" ATen sin/cos/bmm/matmul bitwise unchanged threads="<<nt<<" interop="<<ni<<'\n';return bad||n!=26116;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
