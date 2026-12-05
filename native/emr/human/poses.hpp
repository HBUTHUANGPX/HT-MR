#pragma once
#include "body.hpp"
namespace htmr::emr {
// SciPy matrix conversion; nonorthogonal input needs the explicit pinned
// NumPy LAPACK backend configured for htmr-emr-human.
Eigen::Vector4d scipy_orthogonal_quaternion(const Eigen::Matrix3d&);
Eigen::MatrixXd human_poses(const HumanMotion&,const std::vector<std::string>&,
 const std::vector<std::optional<std::string>>& rotation_names={});
}
