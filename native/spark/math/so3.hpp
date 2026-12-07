#pragma once

#include <Eigen/Core>

namespace htmr::spark {

// Exponential map on SO(3) from axis-angle rotation vector (with second-order Taylor series near
// 0).
Eigen::Matrix3d rodrigues_rotvec(const Eigen::Vector3d& v);

// Extract intrinsic Z-Y-X Euler angles [yaw, pitch, roll] from an SO(3) rotation matrix (Eq. 2c).
Eigen::Vector3d matrix_to_zyx_euler(const Eigen::Matrix3d& R);

// SPARK Eq. (5): Solve upper-triangular affine shear + YZ-scale matrix A such that p_R = A * p_L:
// A = [[1, 0, k_x], [0, s_y, 0], [0, 0, s_z]].
Eigen::Matrix3d solve_main_body_affine(const Eigen::Vector3d& p_L, const Eigen::Vector3d& p_R);

// Project an SO(3) matrix to flat horizontal yaw rotation about +Z.
Eigen::Matrix3d flat_yaw_rotation(const Eigen::Matrix3d& R);

// Minimum-jerk C^2 boundary interpolation profile: 10 s^3 - 15 s^4 + 6 s^5 on [0, 1].
double min_jerk_alpha(double s);

}  // namespace htmr::spark
