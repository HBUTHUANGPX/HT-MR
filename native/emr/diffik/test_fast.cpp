#include "assembly.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
void check(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
template<class A,class B>bool bytes(const A&a,const B&b){return a.rows()==b.rows()&&a.cols()==b.cols()&&(!a.size()||std::memcmp(a.data(),b.data(),a.size()*sizeof(double))==0);}
int main(){
 if(!fast_solver_available())return 77;
 TaskRows t;t.J.resize(5,2);t.J<<1.,2.,3.,-.2,.3,4.,-.7,2.,1.,-.1;t.desired=Eigen::VectorXd::LinSpaced(5,-.3,.7);t.weight=Eigen::VectorXd::LinSpaced(5,.2,1.2);
 Eigen::MatrixXd G(2,2),A(1,2);G<<1.,0.,0.,-1.;A<<1.,1.;
 Eigen::VectorXd h(2),pen(2),b(1),reg(2);h<<-.2,.5;pen<<4.,6.;b<<.3;reg<<.2,.4;
 const auto baseline=assemble(t,reg,.1,G,h,pen,A,b),fast=assemble_fast(t,reg,.1,G,h,pen,A,b);
 check((baseline.qp.P-fast.qp.P).norm()<1e-12&&(baseline.qp.c-fast.qp.c).norm()<1e-12&&std::abs(baseline.cost-fast.cost)<1e-10,"FAST weighted assembly/cost");
 check(bytes(fast.qp.G,G)&&bytes(fast.qp.A,A)&&bytes(fast.qp.h,h)&&bytes(fast.qp.b,b)&&bytes(fast.qp.penalty,pen),"FAST constraints changed");
 State s{Eigen::VectorXd::Ones(1),{Eigen::VectorXd::Zero(1),Eigen::VectorXd(0),Eigen::VectorXd::Zero(1)}};
 auto lin=[](const Eigen::VectorXd&q){Qp p;p.P=Eigen::MatrixXd::Identity(1,1);p.c=q;p.A.resize(0,1);p.b.resize(0);p.G=Eigen::MatrixXd::Ones(1,1);p.h=Eigen::VectorXd::Constant(1,10.);p.penalty=Eigen::VectorXd::Constant(1,100.);return Linearization{p,q.squaredNorm()};};
 Integrate integrate=[](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{return q+v*dt;};
 const auto default_before=step(s,lin,integrate,.1);
 QpOptions o;o.fast=true;o.eps_abs=1e-9;
 reset_fast_solver();const auto f=step(s,lin,integrate,.1,o);
 check(f.converged&&std::abs(f.velocity[0]+1.)<1e-8,"FAST step solution");
 auto rejected=converge(s,[&](const Eigen::VectorXd&q){auto l=lin(q);l.cost=1.;return l;},integrate,300,1.,1e-3,o);
 check(rejected.iterations==10&&rejected.state.q[0]==1.,"FAST rejected-step state leaked");
 auto accepted=converge(s,lin,integrate,300,1.,1e-3,o);
 check(accepted.iterations==1&&std::abs(accepted.state.q[0])<1e-8,"FAST convergence");
 o.fast_reuse=false;const auto cold=step(s,lin,integrate,.1,o);check(bytes(cold.velocity,f.velocity),"FAST cold/reuse experiment");
 const auto default_after=step(s,lin,integrate,.1);const auto assembly_after=assemble(t,reg,.1,G,h,pen,A,b);
 check(bytes(default_before.velocity,default_after.velocity)&&bytes(default_before.state.q,default_after.state.q),"FAST contaminated default solve");
 check(bytes(baseline.qp.P,assembly_after.qp.P)&&bytes(baseline.qp.c,assembly_after.qp.c)&&std::memcmp(&baseline.cost,&assembly_after.cost,sizeof(double))==0,"FAST contaminated default assembly");
 std::cout<<"FAST assembly, constraint preservation, step/converge, default bitwise isolation passed\n";
}
