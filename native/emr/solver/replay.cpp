#include "qp.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace htmr::emr;
int main(int argc,char**argv)try{
 if(argc!=3){std::cerr<<"usage: htmr-emr-qp-replay INPUT.txt OUTPUT.txt\n";return 2;}
 std::ifstream in(argv[1]);std::ofstream out(argv[2]);if(!in||!out)return 2;out<<std::setprecision(17);
 int cases=0;in>>cases;
 for(int k=0;k<cases;++k){int n,m,p,warm;QpOptions options;in>>n>>m>>p>>warm>>options.eps_abs;
 Qp q;q.P.resize(n,n);q.A.resize(m,n);q.G.resize(p,n);q.c.resize(n);q.b.resize(m);q.h.resize(p);q.penalty.resize(p);
 auto matrix=[&](auto&x){for(int i=0;i<x.rows();++i)for(int j=0;j<x.cols();++j)in>>x(i,j);};
 auto vector=[&](auto&x){for(auto&v:x)in>>v;};matrix(q.P);vector(q.c);matrix(q.A);vector(q.b);matrix(q.G);vector(q.h);vector(q.penalty);
 std::optional<WarmStart>s;if(warm){s=WarmStart{Eigen::VectorXd(n),Eigen::VectorXd(m),Eigen::VectorXd(p)};vector(s->x);vector(s->y);vector(s->z);}if(!in)throw std::runtime_error("truncated QP fixture");
 auto r=solve_qp(q,s,options);out<<r.tight.iters<<' '<<r.tight.converged;
 for(const auto*v:{&r.tight.x,&r.tight.y,&r.tight.z})for(double a:*v)out<<' '<<a;out<<'\n';
 }
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
