#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "htmr/emr/math.hpp"
#include "umr/aten_runtime.hpp"
#include <dlfcn.h>
#include <link.h>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
using Vml=void(*)(int,const double*,double*,long long);
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: coexist torch-so {torch-first|runtime-first}");
 auto call=[](double x){return htmr::emr::primitive_sin(x);};
 auto first=std::string(argv[2]); if(first=="runtime-first") (void)call(.731);
 void* torch=dlopen(argv[1],RTLD_NOW|RTLD_GLOBAL);if(!torch)throw std::runtime_error(dlerror());
 umr::initialize_aten_runtime();
 if(first=="torch-first") (void)call(.731);
 auto host=reinterpret_cast<Vml>(dlsym(RTLD_DEFAULT,"vmdSin"));if(!host)throw std::runtime_error("Torch VML symbol not in host namespace");
 double x=.731,actual;host(1,&x,&actual,2|0x00140000|0x100);
 auto isolated=call(x);if(std::memcmp(&actual,&isolated,8)!=0)throw std::runtime_error("host and isolated result unexpectedly differ");
 Dl_info h{},i{};dladdr(reinterpret_cast<void*>(host),&h);
 std::cout<<first<<" host_provider="<<h.dli_fname<<" host_sin="<<std::hexfloat<<actual<<" isolated_sin="<<isolated<<'\n';
 if(strstr(h.dli_fname,"libtorch_cpu")==nullptr)throw std::runtime_error("global symbol did not resolve from Torch");
 constexpr int N=12002;std::vector<std::thread> ts;for(int j=0;j<8;j++)ts.emplace_back([j]{for(int k=0;k<100;k++){double v=htmr::emr::primitive_sin(.001*(j*100+k));if(!std::isfinite(v))std::terminate();}});for(auto&t:ts)t.join();
 dlclose(torch);return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
