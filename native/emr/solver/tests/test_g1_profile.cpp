#include "qp.hpp"
#include <array>
#include <cstring>
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
namespace {
template<class T> T read(std::istream& f) {
 T value{};f.read(reinterpret_cast<char*>(&value),sizeof(value));
 if(!f)throw std::runtime_error("truncated G1 QP fixture");return value;
}
void read_array(std::istream& f,auto& a) {
 for(Eigen::Index i=0;i<a.rows();++i)for(Eigen::Index j=0;j<a.cols();++j)a(i,j)=read<double>(f);
}
}
int main(int argc,char** argv)try {
 if(argc!=2)throw std::runtime_error("expected frozen original G1 FFI fixture path");
 static_assert(std::endian::native==std::endian::little);
 std::ifstream f(argv[1],std::ios::binary);
 const auto count=read<uint64_t>(f),n=read<uint64_t>(f),p=read<uint64_t>(f),m=read<uint64_t>(f);
 if(count!=132||n!=35||p!=372||m!=0)throw std::runtime_error("unexpected G1 fixture dimensions");
 QpOptions options;options.eps_abs=read<double>(f);options.max_iter=read<uint64_t>(f);options.target_kappa=read<double>(f);options.ruiz=true;
 if(options.eps_abs!=1e-5||options.max_iter!=10000||(options.target_kappa!=1e-3&&options.target_kappa!=0.))throw std::runtime_error("unexpected source solver options");
 std::array<uint64_t,3> values{},different{};
 std::array<std::array<uint64_t,11>,3> fields{};
 for(uint64_t k=0;k<count;++k){
  const auto mode=read<uint64_t>(f),step=read<uint64_t>(f),warm=read<uint64_t>(f);
  if(mode!=k/44||step!=k%44||warm!=(mode!=0))throw std::runtime_error("unexpected case ordering");
  Qp q;q.P.resize(n,n);q.c.resize(n);q.A.resize(0,n);q.b.resize(0);q.G.resize(p,n);q.h.resize(p);q.penalty.resize(p);
  read_array(f,q.P);read_array(f,q.c);read_array(f,q.G);read_array(f,q.h);read_array(f,q.penalty);
  WarmStart w{Eigen::VectorXd(n),Eigen::VectorXd(0),Eigen::VectorXd(p)};read_array(f,w.x);read_array(f,w.z);
  auto result=solve_qp(q,warm?std::optional<WarmStart>(w):std::nullopt,options);
  auto minimal_options=options;minimal_options.target_kappa=0.;
  auto minimal=solve_qp_primal_dual(q,warm?std::optional<WarmStart>(w):std::nullopt,minimal_options);
  for(auto pair:{std::pair{&minimal.x,&result.tight.x},std::pair{&minimal.y,&result.tight.y},std::pair{&minimal.z,&result.tight.z}})
   if(pair.first->size()!=pair.second->size()||std::memcmp(pair.first->data(),pair.second->data(),pair.first->size()*sizeof(double)))throw std::runtime_error("minimal QP result differs");
  if(minimal.iters!=result.tight.iters||minimal.converged!=result.tight.converged)throw std::runtime_error("minimal QP status differs");
  uint64_t local=0;int field=0;
  auto check=[&](double actual){const double expected=read<double>(f);++values[mode];
   if(std::bit_cast<uint64_t>(actual)!=std::bit_cast<uint64_t>(expected)){++different[mode];++local;++fields[mode][field];}};
  for(const auto* s:{&result.tight,&result.relaxed})for(const auto* v:{&s->x,&s->t,&s->y,&s->z_t,&s->z}){for(double x:*v)check(x);++field;}
  check(result.tight.converged);check(result.tight.iters);check(result.relaxed.converged);
  if(local)std::cout<<"mode="<<mode<<" step="<<step<<" mismatches="<<local<<'\n';
 }
 if(f.peek()!=EOF)throw std::runtime_error("extra G1 fixture data");
 for(int mode=0;mode<3;++mode){std::cout<<"mode="<<mode<<" cases=44 values="<<values[mode]<<" different="<<different[mode]<<" fields=";for(auto v:fields[mode])std::cout<<v<<',';std::cout<<'\n';}
 return different[0]||different[1]||different[2]?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
