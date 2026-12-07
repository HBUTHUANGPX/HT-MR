#include "spark/math/cwc.hpp"

#include <initializer_list>

namespace htmr::spark {

Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim> build_cwc_matrix(double X, double Y,
                                                                        double mu) {
  Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim> C =
      Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim>::Zero();
  int r = 0;

  // 1) fz >= 0  <=>  -fz <= 0
  C(r++, 2) = -1.0;

  // 2) |fx| <= mu * fz, |fy| <= mu * fz
  C(r, 0) = +1.0;
  C(r++, 2) = -mu;
  C(r, 0) = -1.0;
  C(r++, 2) = -mu;
  C(r, 1) = +1.0;
  C(r++, 2) = -mu;
  C(r, 1) = -1.0;
  C(r++, 2) = -mu;

  // 3) |tx| <= Y * fz, |ty| <= X * fz
  C(r, 3) = +1.0;
  C(r++, 2) = -Y;
  C(r, 3) = -1.0;
  C(r++, 2) = -Y;
  C(r, 4) = +1.0;
  C(r++, 2) = -X;
  C(r, 4) = -1.0;
  C(r++, 2) = -X;

  // 4) tz >= tau_min
  for (int s1 : {-1, +1}) {
    for (int s2 : {-1, +1}) {
      C(r, 0) = s1 * Y;
      C(r, 1) = s2 * X;
      C(r, 2) = -mu * (X + Y);
      C(r, 3) = -s1 * mu;
      C(r, 4) = -s2 * mu;
      C(r, 5) = -1.0;
      ++r;
    }
  }

  // 5) tz <= tau_max
  for (int s1 : {-1, +1}) {
    for (int s2 : {-1, +1}) {
      C(r, 0) = s1 * Y;
      C(r, 1) = s2 * X;
      C(r, 2) = -mu * (X + Y);
      C(r, 3) = +s1 * mu;
      C(r, 4) = +s2 * mu;
      C(r, 5) = +1.0;
      ++r;
    }
  }

  return C;
}

double max_cwc_violation(const Eigen::Matrix<double, kSpatialWrenchDim, 1>& w_local, double X,
                         double Y, double mu) {
  return max_cwc_violation(w_local, build_cwc_matrix(X, Y, mu));
}

}  // namespace htmr::spark
