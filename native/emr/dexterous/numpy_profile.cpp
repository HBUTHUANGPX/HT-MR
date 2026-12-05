#include "numpy_profile.hpp"
#include <Eigen/LU>
#include <Eigen/SVD>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#ifdef HTMR_DEXTEROUS_NUMPY
extern "C" {
void scipy_dgesv_64_(const int64_t *, const int64_t *, double *,
                     const int64_t *, int64_t *, double *, const int64_t *,
                     int64_t *);
void scipy_cblas_dgemm64_(int, int, int, int64_t, int64_t, int64_t, double,
                          const double *, int64_t, const double *, int64_t,
                          double, double *, int64_t);
void scipy_dgelsd_64_(const int64_t *, const int64_t *, const int64_t *,
                      double *, const int64_t *, double *, const int64_t *,
                      double *, const double *, int64_t *, double *,
                      const int64_t *, int64_t *, int64_t *);
}
#endif
#if defined(HTMR_DEXTEROUS_NUMPY_SVML)
#include <immintrin.h>
extern "C" __m512d htmr_hand_numpy_acos8_ha(__m512d);
extern "C" __m512d htmr_hand_numpy_asin8_ha(__m512d);
namespace {
bool svml_available() {
  return __builtin_cpu_supports("avx512f") &&
         __builtin_cpu_supports("avx512dq") &&
         __builtin_cpu_supports("avx512bw") &&
         __builtin_cpu_supports("avx512vl");
}
__attribute__((target("avx512f"))) double svml_acos(double x) {
  alignas(64) double lane[8]{};
  lane[0] = x;
  _mm512_store_pd(lane, htmr_hand_numpy_acos8_ha(_mm512_load_pd(lane)));
  return lane[0];
}
__attribute__((target("avx512f"))) double svml_asin(double x) {
  alignas(64) double lane[8]{};
  lane[0] = x;
  _mm512_store_pd(lane, htmr_hand_numpy_asin8_ha(_mm512_load_pd(lane)));
  return lane[0];
}
} // namespace
#endif
namespace htmr::emr::hand_numpy {
double acos(double x) {
#ifdef HTMR_DEXTEROUS_NUMPY_SVML
  if (svml_available())
    return svml_acos(x);
#endif
  return std::acos(x);
}
double asin(double x) {
#ifdef HTMR_DEXTEROUS_NUMPY_SVML
  if (svml_available())
    return svml_asin(x);
#endif
  return std::asin(x);
}
Eigen::MatrixXd matmul(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b) {
  if (a.cols() != b.rows())
    throw std::invalid_argument("hand matmul dimensions");
#ifdef HTMR_DEXTEROUS_NUMPY
  using Row =
      Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  Row ar = a, br = b, out(a.rows(), b.cols());
  out.setZero();
  if (a.rows() && b.cols() && a.cols())
    scipy_cblas_dgemm64_(101, 111, 111, a.rows(), b.cols(), a.cols(), 1.,
                         ar.data(), a.cols(), br.data(), b.cols(), 0.,
                         out.data(), b.cols());
  return out;
#else
  return a * b;
#endif
}
Eigen::VectorXd least_squares(const Eigen::MatrixXd &A,
                              const Eigen::VectorXd &b) {
  if (A.rows() != b.size())
    throw std::invalid_argument("least squares dimensions");
  if (A.cols() == 0)
    return Eigen::VectorXd{};
#ifdef HTMR_DEXTEROUS_NUMPY
  int64_t m = A.rows(), n = A.cols(), one = 1, lda = std::max<int64_t>(1, m),
          ldb = std::max(m, n), rank = 0, info = 0, lwork = -1;
  Eigen::MatrixXd a = A;
  Eigen::VectorXd rhs = Eigen::VectorXd::Zero(ldb);
  rhs.head(m) = b;
  std::vector<double> s(std::min(m, n));
  double rcond = std::numeric_limits<double>::epsilon() * std::max(m, n),
         query = 0.;
  auto mn = std::min(m, n);
  std::vector<int64_t> iw(std::max<int64_t>(
      1, mn * (14 + 3 * int(std::ceil(std::log2(std::max<int64_t>(1, mn)))))));
  scipy_dgelsd_64_(&m, &n, &one, a.data(), &lda, rhs.data(), &ldb, s.data(),
                   &rcond, &rank, &query, &lwork, iw.data(), &info);
  if (info)
    throw std::runtime_error("hand NumPy least-squares workspace failure");
  lwork = std::max<int64_t>(1, query);
  std::vector<double> w(lwork);
  scipy_dgelsd_64_(&m, &n, &one, a.data(), &lda, rhs.data(), &ldb, s.data(),
                   &rcond, &rank, w.data(), &lwork, iw.data(), &info);
  if (info)
    throw std::runtime_error("hand NumPy least-squares failure");
  return rhs.head(n);
#else
  return A.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b);
#endif
}
Eigen::Matrix3d inverse3(const Eigen::Matrix3d &a) {
#ifdef HTMR_DEXTEROUS_NUMPY
  Eigen::Matrix3d copy = a, out = Eigen::Matrix3d::Identity();
  const int64_t n = 3;
  int64_t piv[3], info = 0;
  scipy_dgesv_64_(&n, &n, copy.data(), &n, piv, out.data(), &n, &info);
  if (info)
    throw std::runtime_error("hand NumPy inverse failed: " +
                             std::to_string(info));
  return out;
#else
  return a.inverse();
#endif
}
Eigen::Matrix3d matmul3(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b) {
#ifdef HTMR_DEXTEROUS_NUMPY
  // NumPy's gufunc inputs here are contiguous row-major 3x3 matrices.
  using Row = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
  Row ar = a, br = b, out;
  scipy_cblas_dgemm64_(101, 111, 111, 3, 3, 3, 1., ar.data(), 3, br.data(), 3,
                       0., out.data(), 3);
  return out;
#else
  return a * b;
#endif
}
} // namespace htmr::emr::hand_numpy
