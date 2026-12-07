#include "assembly.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){TaskRows t;t.J=Eigen::MatrixXd::Identity(2,2);t.desired=Eigen::VectorXd::Ones(2);t.weight.resize(2);t.weight<<2.,3.;Eigen::MatrixXd G(1,2),A(0,2);G<<1.,0.;Eigen::VectorXd h(1),p(1),b(0);h<<-2.;p<<5.;auto l=assemble(t,Eigen::VectorXd::Constant(2,1.),.5,G,h,p,A,b);if(l.qp.P(0,0)!=11.5||l.qp.P(1,1)!=16.5||l.qp.c[0]!=-4.||l.qp.c[1]!=-9.||l.cost!=23.)throw std::runtime_error("weighted QP assembly mismatch");}
