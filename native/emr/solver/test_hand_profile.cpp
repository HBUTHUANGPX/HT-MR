#include "qp.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc,char** argv)try {
 if(argc!=3)throw std::runtime_error("expected QP and FFI fixture paths");
 std::ifstream in(argv[1]),expected(argv[2]);
 int cases,n,m,p,warm;double eps;
 in>>cases>>n>>m>>p>>warm>>eps;
 if(cases!=1||n!=28||m!=0||p!=98||warm!=1)throw std::runtime_error("unexpected hand QP dimensions");
 Qp q;q.P.resize(n,n);q.c.resize(n);q.A.resize(m,n);q.b.resize(m);
 q.G.resize(p,n);q.h.resize(p);q.penalty.resize(p);
 auto read=[&](auto& a){for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j)in>>a(i,j);};
 read(q.P);read(q.c);read(q.A);read(q.b);read(q.G);read(q.h);read(q.penalty);
 WarmStart w{Eigen::VectorXd(n),Eigen::VectorXd(m),Eigen::VectorXd(p)};
 read(w.x);read(w.y);read(w.z);
 if(!in)throw std::runtime_error("truncated QP input");
 int checked=0,mismatched=0;
 auto check=[&](double actual){double wanted;if(!(expected>>wanted))throw std::runtime_error("truncated FFI output");
   ++checked;if(std::bit_cast<std::uint64_t>(actual)!=std::bit_cast<std::uint64_t>(wanted))++mismatched;};
 for(bool use_warm:{true,false}){
   QpOptions o;o.eps_abs=eps;o.target_kappa=use_warm?1e-3:0.;
   auto r=solve_qp(q,use_warm?std::optional<WarmStart>(w):std::nullopt,o);
   for(const auto* s:{&r.tight,&r.relaxed})
     for(const auto* v:{&s->x,&s->t,&s->y,&s->z_t,&s->z})for(double a:*v)check(a);
   check(r.tight.converged);check(r.tight.iters);check(r.relaxed.converged);
 }
 std::string trailing;if(expected>>trailing)throw std::runtime_error("extra FFI output");
 std::cout<<checked<<" doubles checked, "<<mismatched<<" bitwise mismatches\n";
 return mismatched?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
