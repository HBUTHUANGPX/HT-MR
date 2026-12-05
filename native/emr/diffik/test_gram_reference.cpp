#include "assembly.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated Gram fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);auto cases=read<uint32_t>(f);size_t compared=0,different=0;
 for(uint32_t c=0;c<cases;++c){auto rows=read<uint32_t>(f),n=read<uint32_t>(f);htmr::emr::TaskRows t{Eigen::MatrixXd(rows,n),Eigen::VectorXd::Zero(rows),Eigen::VectorXd::Ones(rows)};
  for(unsigned i=0;i<rows;++i)for(unsigned j=0;j<n;++j)t.J(i,j)=read<double>(f);
  auto a=htmr::emr::assemble(t,Eigen::VectorXd::Zero(n),0.,Eigen::MatrixXd(0,n),Eigen::VectorXd(0),Eigen::VectorXd(0),Eigen::MatrixXd(0,n),Eigen::VectorXd(0));
  for(unsigned i=0;i<n;++i)for(unsigned j=0;j<n;++j){double expected=read<double>(f),value=a.qp.P(i,j);++compared;if(std::memcmp(&value,&expected,8)){if(!different)std::cerr<<"first mismatch case="<<c<<" row="<<i<<" col="<<j<<'\n';++different;}}
 }
 if(f.peek()!=EOF)throw std::runtime_error("extra fixture data");std::cout<<cases<<" cases, "<<compared<<" values, "<<different<<" different\n";return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
