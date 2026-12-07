#pragma once
#include "common/runtime_library.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <dlfcn.h>
#include <link.h>
#include <stdexcept>
#include <vector>

#if defined(__linux__) && defined(__x86_64__)
#include <immintrin.h>
extern "C" __m512d htmr_emr_svml_pow8_ha(__m512d, __m512d);
#endif
namespace htmr::emr::bench_thumb_detail {
#if defined(__linux__) && defined(__x86_64__)
__attribute__((target("avx512f"))) inline void
thumb_cube_svml(Eigen::VectorXd &x) {
  for (Eigen::Index i = 0; i < x.size(); i += 8) {
    auto count = std::min<Eigen::Index>(8, x.size() - i);
    auto mask = static_cast<__mmask8>((1u << count) - 1);
    auto v = _mm512_maskz_loadu_pd(mask, x.data() + i);
    _mm512_mask_storeu_pd(x.data() + i, mask,
                          htmr_emr_svml_pow8_ha(v, _mm512_set1_pd(3.)));
  }
}
#endif
// NumPy DOUBLE_power_X86_V4 uses the same native SVML kernel as stance_ramp.
// Neither repeated multiplication nor scalar libm pow is bitwise equivalent.
inline Eigen::VectorXd thumb_cube(Eigen::VectorXd x) {
#if defined(__linux__) && defined(__x86_64__)
  if (__builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
      __builtin_cpu_supports("avx512bw") &&
      __builtin_cpu_supports("avx512vl")) {
    thumb_cube_svml(x);
    return x;
  }
#endif
  for (Eigen::Index i = 0; i < x.size(); ++i)
    x[i] = std::pow(x[i], 3.);
  return x;
}

extern "C" double scipy_cblas_ddot64_(int64_t, const double *, int64_t,
                                      const double *, int64_t);
extern "C" void scipy_cblas_dgemv64_(int, int, int64_t, int64_t, double,
                                     const double *, int64_t, const double *,
                                     int64_t, double, double *, int64_t);
inline double thumb_dot(const Eigen::VectorXd &a, const Eigen::VectorXd &b) {
  return scipy_cblas_ddot64_(a.size(), a.data(), 1, b.data(), 1);
}
inline double thumb_norm(const Eigen::VectorXd &a) {
  return std::sqrt(thumb_dot(a, a));
}
// Match the pinned ndarray layout: J and SciPy U/VT are C-order;
// J.T, U.T, and V=VT.T are F-order. GEMV reduction depends on layout.
inline Eigen::VectorXd thumb_mv(const Eigen::MatrixXd &a,
                                const Eigen::VectorXd &x,
                                bool fortran = false) {
  Eigen::VectorXd y(a.rows());
  if (fortran)
    scipy_cblas_dgemv64_(102, 111, a.rows(), a.cols(), 1., a.data(), a.rows(),
                         x.data(), 1, 0., y.data(), 1);
  else {
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> r =
        a;
    scipy_cblas_dgemv64_(101, 111, a.rows(), a.cols(), 1., r.data(), a.cols(),
                         x.data(), 1, 0., y.data(), 1);
  }
  return y;
}
// scipy.optimize uses SciPy's LP64 gesdd, while its dot/norm operations
// dispatch to NumPy's ILP64 BLAS. Keep these providers separate from ATen.
inline void *thumb_scipy_symbol(const char *name) {
  static void *handle = [] {
    auto path =
        htmr::runtime::library("emr-scipy", "HTMR_EMR_SCIPY_BLAS_LIBRARY");
    void *h = dlmopen(LM_ID_NEWLM, path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!h)
      throw std::runtime_error(std::string("thumb SciPy provider: ") +
                               dlerror());
    return h;
  }();
  void *p = dlsym(handle, name);
  if (!p)
    throw std::runtime_error(std::string("thumb SciPy symbol missing: ") +
                             name);
  return p;
}
struct ThumbSvd {
  Eigen::MatrixXd u, v;
  Eigen::VectorXd s;
  explicit ThumbSvd(const Eigen::MatrixXd &input) {
    using Fn = void (*)(const char *, const int *, const int *, double *,
                        const int *, double *, double *, const int *, double *,
                        const int *, double *, const int *, int *, int *);
    static auto fn = reinterpret_cast<Fn>(thumb_scipy_symbol("scipy_dgesdd_"));
    int m = input.rows(), n = input.cols(), k = std::min(m, n), ldu = m,
        ldvt = k, lwork = -1, info = 0;
    char job = 'S';
    Eigen::MatrixXd a = input, vt(k, n);
    u.resize(m, k);
    s.resize(k);
    std::vector<int> iw(8 * k);
    double query;
    fn(&job, &m, &n, a.data(), &m, s.data(), u.data(), &ldu, vt.data(), &ldvt,
       &query, &lwork, iw.data(), &info);
    if (info)
      throw std::runtime_error("thumb gesdd workspace query failed");
    lwork = int(query);
    std::vector<double> work(lwork);
    a = input;
    fn(&job, &m, &n, a.data(), &m, s.data(), u.data(), &ldu, vt.data(), &ldvt,
       work.data(), &lwork, iw.data(), &info);
    if (info)
      throw std::runtime_error("thumb gesdd failed");
    v = vt.transpose();
  }
};
} // namespace htmr::emr::bench_thumb_detail
