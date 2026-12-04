#pragma once
#include <Eigen/Core>
namespace htmr::emr {
struct ConstraintRows { Eigen::MatrixXd G; Eigen::VectorXd h,penalty; };
ConstraintRows joint_limits(const Eigen::VectorXd&positions,const Eigen::VectorXd&lower,const Eigen::VectorXd&upper,const Eigen::VectorXd&vmin,const Eigen::VectorXd&vmax,int floating_dofs,double gain=10.,double penalty=1e6);
}
