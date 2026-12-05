#include "assembly.hpp"
#include <array>
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
namespace {
template<class T>T read(std::istream& f){
 T value{};f.read(reinterpret_cast<char*>(&value),sizeof(value));
 if(!f)throw std::runtime_error("truncated original-QP fixture");return value;
}
}
int main(int argc,char**argv)try {
 static_assert(std::endian::native==std::endian::little);
 if(argc!=2)throw std::runtime_error("expected original-QP fixture path");
 std::ifstream f(argv[1],std::ios::binary);
 const auto cases=read<uint32_t>(f);
 if(!cases||cases>100000)throw std::runtime_error("invalid fixture case count");
 std::array<uint64_t,3> different{},values{};
 for(uint32_t index=0;index<cases;++index){
  const auto r=read<uint32_t>(f),n=read<uint32_t>(f);
  if(r>65536||!n||n>1024)throw std::runtime_error("invalid fixture dimensions");
  htmr::emr::TaskRows t{Eigen::MatrixXd(r,n),Eigen::VectorXd(r),Eigen::VectorXd(r)};
  for(unsigned i=0;i<r;++i)for(unsigned j=0;j<n;++j)t.J(i,j)=read<double>(f);
  for(auto* v:{&t.desired,&t.weight})for(auto& x:*v)x=read<double>(f);
  Eigen::VectorXd reg(n);for(auto& x:reg)x=read<double>(f);
  const double damping=read<double>(f);
  const auto result=htmr::emr::assemble(t,reg,damping,Eigen::MatrixXd(0,n),Eigen::VectorXd(0),Eigen::VectorXd(0),Eigen::MatrixXd(0,n),Eigen::VectorXd(0));
  std::array<uint64_t,3> local{};
  auto check=[&](double actual,int part){
   const double expected=read<double>(f);++values[part];
   if(std::bit_cast<uint64_t>(actual)!=std::bit_cast<uint64_t>(expected)){
    ++different[part];++local[part];
   }
  };
  for(unsigned i=0;i<n;++i)for(unsigned j=0;j<n;++j)check(result.qp.P(i,j),0);
  for(double x:result.qp.c)check(x,1);check(result.cost,2);
  if(local[0]||local[1]||local[2])std::cout<<"case="<<index<<" rows="<<r<<" columns="<<n<<" P="<<local[0]<<" c="<<local[1]<<" cost="<<local[2]<<'\n';
 }
 if(f.peek()!=EOF)throw std::runtime_error("extra original-QP fixture data");
 std::cout<<"cases="<<cases<<'\n';
 for(int part=0;part<3;++part)std::cout<<"part="<<part<<" values="<<values[part]<<" different="<<different[part]<<'\n';
 return different[0]||different[1]||different[2]?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
