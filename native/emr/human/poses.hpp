#pragma once
#include "body.hpp"
namespace htmr::emr {
// SciPy orthogonal-matrix branch. Nonorthogonal SVD projection is not yet ported.
Eigen::Vector4d scipy_orthogonal_quaternion(const Eigen::Matrix3d&);
Eigen::MatrixXd human_poses(const HumanMotion&,const std::vector<std::string>&,
 const std::vector<std::optional<std::string>>& rotation_names={});
}
