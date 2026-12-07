#include "qp.hpp"
#include <cstring>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
static void check(bool b){if(!b)throw std::runtime_error("QP parity check failed");}
static void equal(const Eigen::VectorXd&a,const Eigen::VectorXd&b){check(a.size()==b.size());check(std::memcmp(a.data(),b.data(),a.size()*sizeof(double))==0);}
int main(){
 Qp q; q.P=Eigen::MatrixXd::Identity(2,2);q.c=Eigen::VectorXd::Constant(2,-2.);q.A.resize(0,2);q.b.resize(0);q.G=Eigen::MatrixXd::Identity(2,2);q.h=Eigen::VectorXd::Ones(2);q.penalty=Eigen::VectorXd::Constant(2,100.);
 for(bool use_warm:{false,true}){
  std::optional<WarmStart>w;
  if(use_warm)w=WarmStart{Eigen::VectorXd::Zero(2),Eigen::VectorXd(0),Eigen::VectorXd::Zero(2)};
  auto r=solve_qp(q,w);
  QpOptions step_options;step_options.target_kappa=0.;
  auto minimal=solve_qp_primal_dual(q,w,step_options);
  equal(minimal.x,r.tight.x);equal(minimal.y,r.tight.y);equal(minimal.z,r.tight.z);
  check(minimal.iters==r.tight.iters&&minimal.converged==r.tight.converged);
  elastiqp::das::Solver oracle;oracle.settings.eps_abs=1e-5;oracle.settings.ruiz=true;
  oracle.setup(q.P,q.c,q.A,q.b,q.G,q.h,q.penalty);
  if(w)oracle.set_warm_start(w->x,w->y,w->z);
  auto tight=oracle.solve();auto relaxed=oracle.relax(1e-3,1e-6,50);
  equal(r.tight.x,tight.x);equal(r.tight.y,tight.y);equal(r.tight.z,tight.z);equal(r.relaxed.x,relaxed.x);
  check(r.tight.iters==tight.iters && r.tight.converged==tight.converged);
  check(r.tight.converged && (r.tight.x.array()-1).abs().maxCoeff()<1e-4);
 }
 std::cout<<"Native FFI dispatch semantics checked; JAX trajectory parity not established\n";
}
