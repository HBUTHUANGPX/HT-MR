#include "frame_task.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated frame fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);auto count=read<uint32_t>(f);std::vector<htmr::emr::TrackedFrame> frames(count);Eigen::VectorXd expected(6*count);
 for(unsigned i=0;i<count;++i){auto&t=frames[i];
  for(auto&v:t.position)v=read<double>(f);
  for(int a=0;a<3;++a)for(int b=0;b<3;++b)t.rotation(a,b)=read<double>(f);
  for(auto&v:t.target)v=read<double>(f);
  for(int a=0;a<3;++a)for(int b=0;b<3;++b)t.target_rotation(a,b)=read<double>(f);
  t.gain_position=read<double>(f);t.gain_rotation=read<double>(f);t.Jv=t.Jw=Eigen::MatrixXd::Zero(3,35);
  for(int k=0;k<6;++k)expected[6*i+k]=read<double>(f);
 }
 if(f.peek()!=EOF)throw std::runtime_error("extra frame fixture data");auto result=htmr::emr::frame_task(frames);size_t different=0;
 for(Eigen::Index i=0;i<expected.size();++i)if(std::memcmp(&expected[i],&result.desired[i],8))++different;
 std::cout<<expected.size()<<" values, "<<different<<" different\n";return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
