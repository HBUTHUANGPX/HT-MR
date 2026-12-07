#pragma once
#include <Eigen/Core>

namespace htmr::spark {

// 6D Rectangular Contact Wrench Cone (Caron-Pham-Nakamura, SPARK Eq. 17-18)
// for a wrench w = [fx, fy, fz, tx, ty, tz]^T expressed in the local sole frame
// with support rectangle [-X, X] x [-Y, Y] and friction coefficient mu > 0.
// Returns C (17 x 6) such that C * w <= 0 iff w is inside the exact 6D CWC
// (add optional max_fz upper bound separately when bounding NLP variables).
Eigen::Matrix<double, 17, 6> build_cwc_matrix(double half_length_x,
                                              double half_width_y,
                                              double mu);

// Maximum positive violation max_i (C * w)_i (<= 0 means strictly feasible).
double max_cwc_violation(const Eigen::Matrix<double, 6, 1>& w_local,
                         double half_length_x,
                         double half_width_y,
                         double mu);

}  // namespace htmr::spark
