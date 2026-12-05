#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <utility>

namespace htmr::emr {
// xla_vector_lane describes the compiled four-pair distances kernel, not a
// property of the geometry. Its scalar remainder and the no-selection rows
// kernel contract all return coordinates. See docs/design/ubuntu-capsule.md.
inline std::pair<Eigen::Vector3d, Eigen::Vector3d> segment_closest_points(
    const Eigen::Vector3d& a0, const Eigen::Vector3d& a1,
    const Eigen::Vector3d& b0, const Eigen::Vector3d& b1,
    double eps = 1e-12, bool xla_vector_lane = false) {
  const Eigen::Vector3d d1 = a1 - a0, d2 = b1 - b0, r = a0 - b0;
  auto dot = [](const Eigen::Vector3d& x, const Eigen::Vector3d& y) {
#if defined(__linux__) && defined(__x86_64__)
    return std::fma(x[2], y[2], std::fma(x[1], y[1], x[0] * y[0]));
#else
    return x.dot(y);
#endif
  };
#if defined(__linux__) && defined(__x86_64__)
  // The square-reduction kernel rounds y*y before contracting x*x and z*z.
  auto square = [](const Eigen::Vector3d& v) {
    return std::fma(v[2], v[2], std::fma(v[0], v[0], v[1] * v[1]));
  };
  auto madd = [](double x, double y, double z) { return std::fma(x, y, z); };
#else
  auto square = [&](const Eigen::Vector3d& v) { return dot(v, v); };
  auto madd = [](double x, double y, double z) { return x * y + z; };
#endif
  const double a = square(d1), e = square(d2), f = dot(d2, r);
  const double c = dot(d1, r), b = dot(d1, d2), denom = madd(a, e, -b * b);
  double s = denom > eps ? std::clamp(madd(b, f, -c * e) / denom, 0., 1.) : 0.;
  if (!(e > eps)) s = std::clamp(-c / (a > eps ? a : 1.), 0., 1.);
  if (!(a > eps)) s = 0.;
  const double t = e > eps ? madd(b, s, f) / e : 0.;
  const double tc = std::clamp(t, 0., 1.);
  if (t != tc && a > eps) s = std::clamp(madd(tc, b, -c) / a, 0., 1.);
#if defined(__linux__) && defined(__x86_64__)
  Eigen::Vector3d pa, pb;
  for (int k = 0; k < 3; ++k) {
    // LLVM interleaves vector z lanes before adding, preventing contraction.
    pa[k] = xla_vector_lane && k == 2 ? a0[k] + s * d1[k] : std::fma(s, d1[k], a0[k]);
    pb[k] = xla_vector_lane && k == 2 ? b0[k] + tc * d2[k] : std::fma(tc, d2[k], b0[k]);
  }
  return {pa, pb};
#else
  return {a0 + s * d1, b0 + tc * d2};
#endif
}
} // namespace htmr::emr
