#pragma once
#include <Eigen/Core>

// Internal geometry preparation arithmetic. Provider selection is compiled in
// this library, not in consumers. The optional pinned NumPy ILP64 provider is
// selected by HTMR_DEXTEROUS_NUMPY; otherwise these operations use Eigen.
namespace htmr::emr::geometry_backend {
Eigen::Vector3d rotate(const Eigen::Matrix<double, 4, 4, Eigen::RowMajor> &,
                       const Eigen::Vector3d &, bool transpose);
Eigen::Matrix4d inverse4(const Eigen::Matrix4d &);
double dot3(const Eigen::Vector3d &, const Eigen::Vector3d &);
Eigen::VectorXd
project_rows(const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> &,
             const Eigen::Vector3d &);
// X^T X for already centered N-by-3 samples; no mean or N-1 scaling.
Eigen::Matrix3d centered_gram(
    const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> &);
Eigen::Vector3d principal_axis(const Eigen::Matrix3d &);
} // namespace htmr::emr::geometry_backend
