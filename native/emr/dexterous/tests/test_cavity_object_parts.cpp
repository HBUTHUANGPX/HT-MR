#include "cavity_object_parts.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
namespace {
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated cavity fixture");return v;}
void need(bool v,const char*s){if(!v)throw std::runtime_error(s);}
}
int main(int argc,char**argv){try{
 need(argc==2,"expected cavity fixture");std::ifstream f(argv[1],std::ios::binary);char magic[4];f.read(magic,4);need(f&&std::string(magic,4)=="CPV1","cavity fixture magic");auto n=read<uint32_t>(f);size_t values=0,bad=0;
 for(uint32_t i=0;i<n;++i){auto len=read<uint32_t>(f);std::string name(len,'\0');f.read(name.data(),len);HandCavitySolid s;size_t count=1;for(int k=0;k<3;++k){s.shape[k]=read<uint32_t>(f);count*=s.shape[k];}for(double&v:s.origin)v=read<double>(f);s.pitch=read<double>(f);HandCavityPartsOptions o;o.min_depth_m=read<double>(f);o.max_planes=read<uint32_t>(f);o.max_parts=read<uint32_t>(f);o.step=read<uint32_t>(f);s.depth.resize(count);for(float&v:s.depth)v=read<float>(f);
 auto result=prepare_hand_cavity_parts(s,o);auto parts=read<uint32_t>(f);if(result.parts.size()!=parts){std::cerr<<name<<" parts actual="<<result.parts.size()<<" expected="<<parts<<'\n';return 1;}
 auto same=[&](double a,double b){++values;if(std::bit_cast<uint64_t>(a)!=std::bit_cast<uint64_t>(b)){if(bad<10)std::cerr<<name<<" value="<<values<<" actual="<<std::hexfloat<<a<<" expected="<<b<<std::defaultfloat<<'\n';++bad;}};
 for(auto&p:result.parts){auto vertices=read<uint32_t>(f);need(vertices==p.size(),"cavity hull count");for(auto&v:p)for(double x:v)same(x,read<double>(f));}
 same(result.report.min_depth_mm,read<double>(f));same(result.report.covered,read<double>(f));need(result.report.parts==read<uint32_t>(f),"report part count");need(result.report.dropped_pieces==read<uint32_t>(f),"report dropped count");std::cout<<name<<" parts="<<parts<<" covered="<<result.report.covered<<" dropped="<<result.report.dropped_pieces<<'\n';
 }
 auto rejects=[](auto fn){try{fn();}catch(const std::invalid_argument&){return;}throw std::runtime_error("invalid cavity input accepted");};
 HandCavitySolid empty;empty.origin.setZero();empty.shape=Eigen::Vector3i(2,2,2);empty.depth.assign(8,0.);
 rejects([&]{auto bad=empty;bad.depth.pop_back();prepare_hand_cavity_parts(bad);});
 rejects([&]{HandCavityPartsOptions o;o.step=0;prepare_hand_cavity_parts(empty,o);});
 rejects([&]{auto bad=empty;bad.pitch=0;prepare_hand_cavity_parts(bad);});
 rejects([&]{auto bad=empty;bad.depth[0]=NAN;prepare_hand_cavity_parts(bad);});
 need(f.peek()==std::char_traits<char>::eof(),"trailing fixture");std::cout<<"cases="<<n<<" values="<<values<<" bit_mismatches="<<bad<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
