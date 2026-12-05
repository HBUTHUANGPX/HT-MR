#include "no_slip.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated no-slip fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);auto count=read<uint32_t>(f),nv=read<uint32_t>(f),feet=read<uint32_t>(f);
 htmr::emr::NoSlipOptions o;o.weight=read<double>(f);o.sigma=read<double>(f);o.plant_weight=read<double>(f);o.plant_gain=read<double>(f);o.plant_margin=read<double>(f);o.plant_sigma=read<double>(f);
 Eigen::VectorXd contact(feet);for(auto&v:contact)v=read<double>(f);std::vector<htmr::emr::FootPoint> points;
 for(unsigned i=0;i<count;++i){double z=read<double>(f);int foot=read<int32_t>(f);Eigen::MatrixXd J(3,nv);for(int k=0;k<3;++k)for(unsigned j=0;j<nv;++j)J(k,j)=read<double>(f);points.push_back({z,foot,J});}
 auto result=htmr::emr::no_slip(points,contact,o);size_t values=0,different=0;
 auto check=[&](double v){auto expected=read<double>(f);++values;if(std::memcmp(&v,&expected,8)){++different;if(different<12)std::cerr<<"index="<<values-1<<" got="<<std::hexfloat<<v<<" expected="<<expected<<'\n';}};
 for(int i=0;i<result.J.rows();++i)for(int j=0;j<result.J.cols();++j)check(result.J(i,j));for(auto v:result.desired)check(v);for(auto v:result.weight)check(v);
 if(f.peek()!=EOF)throw std::runtime_error("extra no-slip fixture data");std::cout<<values<<" values, "<<different<<" different\n";return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
