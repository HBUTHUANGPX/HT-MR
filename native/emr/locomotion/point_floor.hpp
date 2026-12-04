#pragma once
#include "joint_limits.hpp"
#include <vector>
namespace htmr::emr {
ConstraintRows point_floor(const Eigen::VectorXd&heights,const Eigen::MatrixXd&z_jacobian,double gain,double penalty,double margin,int max_rows=-1);
}
