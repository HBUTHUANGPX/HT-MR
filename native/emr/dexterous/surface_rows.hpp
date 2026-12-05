#pragma once
#include <Eigen/Core>
#include <cmath>
namespace htmr::emr::surface_detail {
inline Eigen::MatrixXd point_jacobian(const Eigen::MatrixXd& jv,
 const Eigen::MatrixXd& jw,const Eigen::Vector3d& d){
 Eigen::Matrix3d skew;skew<<0.,-d[2],d[1],d[2],0.,-d[0],-d[1],d[0],0.;
 Eigen::MatrixXd out=jv;
 for(Eigen::Index i=0;i<3;++i)for(Eigen::Index j=0;j<jv.cols();++j){
  double value=0.;for(int k=0;k<3;++k)value=std::fma(skew(i,k),jw(k,j),value);
  out(i,j)-=value;
 }
 return out;
}
inline Eigen::RowVectorXd weighted_surface_row(const Eigen::Vector3d& gradient,
 const Eigen::MatrixXd& jacobian,double weight){
 Eigen::RowVectorXd out(jacobian.cols());
 for(Eigen::Index j=0;j<jacobian.cols();++j){
  double value=0.;for(int k=0;k<3;++k)value=std::fma(gradient[k],jacobian(k,j),value);
  out[j]=weight*value;
 }
 return out;
}
}
