#pragma once
#include <cmath>

namespace htmr::emr::detail {
// Pinned SciPy 1.18.1 wheel arithmetic: Linux x86_64 scalar Cython
// reductions versus the previously verified macOS AArch64 contractions.
inline double scipy_norm3(double x, double y, double z) {
#if defined(__linux__) && defined(__x86_64__)
  return std::sqrt((x*x + y*y) + z*z);
#else
  return std::sqrt(std::fma(z,z,std::fma(x,x,y*y)));
#endif
}
inline double scipy_norm4(double x, double y, double z, double w) {
#if defined(__linux__) && defined(__x86_64__)
  return std::sqrt(((x*x + y*y) + z*z) + w*w);
#else
  return std::sqrt(std::fma(w,w,std::fma(z,z,std::fma(x,x,y*y))));
#endif
}
// NumPy 2.5.5 einsum("tab,b->ta"): pair 0/2, then lane 1.
inline double numpy_einsum3(double a, double b, double c,
                            double x, double y, double z) {
#if defined(__linux__) && defined(__x86_64__)
  return (a*x + c*z) + b*y;
#else
  return std::fma(c,z,a*x) + b*y;
#endif
}
} // namespace htmr::emr::detail
