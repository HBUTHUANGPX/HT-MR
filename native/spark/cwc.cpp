#include "cwc.hpp"
#include <algorithm>
#include <cmath>

namespace htmr::spark {

Eigen::Matrix<double, 17, 6> build_cwc_matrix(double X, double Y, double mu) {
  Eigen::Matrix<double, 17, 6> C = Eigen::Matrix<double, 17, 6>::Zero();
  int r = 0;

  // 1) fz >= 0  <=>  -fz <= 0
  C(r++, 2) = -1.0;

  // 2) |fx| <= mu * fz, |fy| <= mu * fz
  C(r, 0) = +1.0; C(r++, 2) = -mu;
  C(r, 0) = -1.0; C(r++, 2) = -mu;
  C(r, 1) = +1.0; C(r++, 2) = -mu;
  C(r, 1) = -1.0; C(r++, 2) = -mu;

  // 3) |tx| <= Y * fz, |ty| <= X * fz
  C(r, 3) = +1.0; C(r++, 2) = -Y;
  C(r, 3) = -1.0; C(r++, 2) = -Y;
  C(r, 4) = +1.0; C(r++, 2) = -X;
  C(r, 4) = -1.0; C(r++, 2) = -X;

  // 4) tz >= tau_min  <=>
  //    -mu*(X+Y)*fz + s1*(Y*fx - mu*tx) + s2*(X*fy - mu*ty) - tz <= 0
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

  // 5) tz <= tau_max  <=>
  //    +tz - mu*(X+Y)*fz + s1*(Y*fx + mu*tx) + s2*(X*fy + mu*ty) <= 0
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

double max_cwc_violation(const Eigen::Matrix<double, 6, 1>& w_local,
                         double X,
                         double Y,
                         double mu) {
  const auto C = build_cwc_matrix(X, Y, mu);
  const Eigen::Matrix<double, 17, 1> v = C * w_local;
  return std::max(0.0, v.maxCoeff());
}

}  // namespace htmr::spark
