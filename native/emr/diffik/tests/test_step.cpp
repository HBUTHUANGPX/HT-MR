#include "step.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
void check(bool b){if(!b)throw std::runtime_error("diffik semantic regression");}
int main(){
 State s{Eigen::VectorXd::Ones(1),{Eigen::VectorXd::Zero(1),Eigen::VectorXd(0),Eigen::VectorXd(0)}};
 auto lin=[](const Eigen::VectorXd&q){Qp p;p.P=Eigen::MatrixXd::Identity(1,1);p.c=q;p.A.resize(0,1);p.b.resize(0);p.G.resize(0,1);p.h.resize(0);p.penalty.resize(0);return Linearization{p,q.squaredNorm()};};
 Integrate integration=[](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{return q+v*dt;};
 auto c=converge(s,lin,integration,300,1.,1e-3);check(c.iterations==1);check(std::abs(c.state.q[0])<1e-6);
 auto same_cost=[&](const Eigen::VectorXd&q){auto l=lin(q);l.cost=1.;return l;};
 auto rejected=converge(s,same_cost,integration,300,1.,1e-3);check(rejected.iterations==10);check(rejected.state.q[0]==1.);
 auto zero=converge(s,lin,integration,0,1.,1e-3);check(zero.iterations==0 && zero.state.q[0]==1.);
 Eigen::VectorXd q=Eigen::VectorXd::Zero(8),v=Eigen::VectorXd::Zero(7);q[3]=1.;v[0]=2.;v[6]=3.;auto moved=integrate_quaternion_base(q,v,.5);check(moved[0]==1. && moved[3]==1. && moved[7]==1.5);
 std::cout<<"Initialization accept/reject/state and base integration checks passed\n";
}
