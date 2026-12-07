#include "smooth_step.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){State s{Eigen::VectorXd::Ones(1),{Eigen::VectorXd::Zero(1),Eigen::VectorXd(0),Eigen::VectorXd(0)}};SmoothState initial{s,Eigen::MatrixXd::Zero(2,1),Eigen::VectorXd::Zero(1)};
Linearize l=[](const Eigen::VectorXd&q){Qp p;p.P=Eigen::MatrixXd::Identity(1,1);p.c=q;p.A.resize(0,1);p.b.resize(0);p.G.resize(0,1);p.h.resize(0);p.penalty.resize(0);return Linearization{p,q.squaredNorm()};};
Integrate integrate=[](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{return q+v*dt;};
auto out=smooth_step(initial,l,integrate,.5,{Eigen::VectorXd::Zero(1),0},initial.activity);if(std::abs(out.state.q[0]-.25)>1e-8)throw std::runtime_error("full dt must be used for both substeps");}
