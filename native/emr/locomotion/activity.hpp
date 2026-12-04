#pragma once
#include <Eigen/Core>
namespace htmr::emr {
Eigen::VectorXd local_collision_activity(const Eigen::VectorXd&clearance,const Eigen::MatrixXd&pair_mask,const Eigen::VectorXd&previous,double near=.01,double decay=.85);
}
