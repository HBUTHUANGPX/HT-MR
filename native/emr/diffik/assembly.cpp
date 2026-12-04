#include "assembly.hpp"
#include <stdexcept>
namespace htmr::emr {
Linearization assemble(const TaskRows&t,const Eigen::VectorXd&reg,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b){
 const auto n=t.J.cols(),r=t.J.rows();
 if(t.desired.size()!=r||t.weight.size()!=r||reg.size()!=n||G.cols()!=n||G.rows()!=h.size()||h.size()!=penalty.size()||A.cols()!=n||A.rows()!=b.size())throw std::invalid_argument("diff IK row dimensions");
 Eigen::MatrixXd WJ=t.weight.asDiagonal()*t.J;Eigen::VectorXd wv=t.weight.cwiseProduct(t.desired);
 const double error=wv.squaredNorm();Qp q;q.P=WJ.transpose()*WJ;q.P.diagonal()+=reg.array().matrix();q.P.diagonal().array()+=damping*error;
 q.c=-(wv.transpose()*WJ).transpose();q.G=G;q.h=h;q.penalty=penalty;q.A=A;q.b=b;
 return {std::move(q),error+(-h).cwiseMax(0.).dot(penalty)+1e6*b.cwiseAbs().sum()};
}
}
