#pragma once

#include <Eigen/Core>

#include "spark/contracts/constants.hpp"

namespace htmr::spark {

// 6D Rectangular Contact Wrench Cone (Caron-Pham-Nakamura, SPARK Eq. 17-18)
// for a wrench w = [fx, fy, fz, tx, ty, tz]^T expressed in the local sole frame
// with support rectangle [-X, X] x [-Y, Y] and friction coefficient mu > 0.
// Returns C (17 x 6) such that C * w <= 0 iff w is inside the exact 6D CWC.
Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim> build_cwc_matrix(double half_length_x,
                                                                        double half_width_y,
                                                                        double mu);

// Maximum positive violation max_i (C * w)_i using a prebuilt CWC matrix (zero allocation).
inline double max_cwc_violation(
    const Eigen::Matrix<double, kSpatialWrenchDim, 1>& w_local,
    const Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim>& cwc_matrix) {
  const Eigen::Matrix<double, kCwcRowCount, 1> v = cwc_matrix * w_local;
  const double m = v.maxCoeff();
  return m > 0.0 ? m : 0.0;
}

// Convenience overload from scalar parameters (for offline/test callers).
double max_cwc_violation(const Eigen::Matrix<double, kSpatialWrenchDim, 1>& w_local,
                         double half_length_x, double half_width_y, double mu);

}  // namespace htmr::spark
