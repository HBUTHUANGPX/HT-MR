#pragma once
#include <Eigen/Core>
namespace htmr::emr {
// Columns are contiguous [xyz,wxyz] groups; rows are time.
Eigen::MatrixXd smooth_poses(const Eigen::MatrixXd&,double dt,double sigma_position,double sigma_rotation);
}
