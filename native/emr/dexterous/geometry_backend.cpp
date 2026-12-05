#include "geometry_backend.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <cstdint>
#include <stdexcept>
#ifdef HTMR_DEXTEROUS_NUMPY
extern "C" {
void scipy_dgesv_64_(const int64_t *, const int64_t *, double *,
                     const int64_t *, int64_t *, double *, const int64_t *,
                     int64_t *);
double scipy_cblas_ddot64_(int64_t, const double *, int64_t, const double *,
                           int64_t);
void scipy_cblas_dgemv64_(int, int, int64_t, int64_t, double, const double *,
                          int64_t, const double *, int64_t, double, double *,
                          int64_t);
void scipy_cblas_dsyrk64_(int, int, int, int64_t, int64_t, double,
                          const double *, int64_t, double, double *, int64_t);
void scipy_dsyevd_64_(const char *, const char *, const int64_t *, double *,
                      const int64_t *, double *, double *, const int64_t *,
                      int64_t *, const int64_t *, int64_t *);
}
#endif
namespace htmr::emr::geometry_backend {
Eigen::Vector3d rotate(const Eigen::Matrix<double, 4, 4, Eigen::RowMajor> &m,
                       const Eigen::Vector3d &v, bool transpose) {
#ifdef HTMR_DEXTEROUS_NUMPY
  Eigen::Vector3d out;
  scipy_cblas_dgemv64_(101, transpose ? 112 : 111, 3, 3, 1., m.data(), 4,
                       v.data(), 1, 0., out.data(), 1);
  return out;
#else
  if (transpose)
    return m.topLeftCorner<3, 3>().transpose() * v;
  return m.topLeftCorner<3, 3>() * v;
#endif
}
Eigen::Matrix4d inverse4(const Eigen::Matrix4d &a) {
#ifdef HTMR_DEXTEROUS_NUMPY
  Eigen::Matrix4d x = a, out = Eigen::Matrix4d::Identity();
  const int64_t n = 4;
  int64_t p[4], info = 0;
  scipy_dgesv_64_(&n, &n, x.data(), &n, p, out.data(), &n, &info);
  if (info)
    throw std::runtime_error("geometry inverse4 failed");
  return out;
#else
  return a.inverse();
#endif
}
double dot3(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
#ifdef HTMR_DEXTEROUS_NUMPY
  return scipy_cblas_ddot64_(3, a.data(), 1, b.data(), 1);
#else
  return a.dot(b);
#endif
}
Eigen::VectorXd
project_rows(const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> &a,
             const Eigen::Vector3d &b) {
  Eigen::VectorXd o(a.rows());
  if (!a.rows())
    return o;
#ifdef HTMR_DEXTEROUS_NUMPY
  scipy_cblas_dgemv64_(101, 111, a.rows(), 3, 1., a.data(), 3, b.data(), 1, 0.,
                       o.data(), 1);
#else
  o.noalias() = a * b;
#endif
  return o;
}
Eigen::Matrix3d centered_gram(
    const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> &x) {
#ifdef HTMR_DEXTEROUS_NUMPY
  if (!x.rows())
    return Eigen::Matrix3d::Zero();
  // NumPy recognizes the transposed shared buffer and uses SYRK, not GEMM.
  Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::RowMajor> t = x.transpose();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> r = Eigen::Matrix3d::Zero();
  scipy_cblas_dsyrk64_(101, 121, 111, 3, x.rows(), 1., t.data(), x.rows(), 0.,
                       r.data(), 3);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < i; ++j)
      r(i, j) = r(j, i);
  return Eigen::Matrix3d(r);
#else
  Eigen::Matrix3d r = Eigen::Matrix3d::Zero();
  for (int i = 0; i < x.rows(); ++i) {
    Eigen::Vector3d d = x.row(i);
    r.noalias() += d * d.transpose();
  }
  return r;
#endif
}
Eigen::Vector3d principal_axis(const Eigen::Matrix3d &a) {
#ifdef HTMR_DEXTEROUS_NUMPY
  Eigen::Matrix3d v = a;
  double w[3], q;
  int64_t iq, n = 3, lw = -1, li = -1, info;
  char job = 'V', uplo = 'L';
  scipy_dsyevd_64_(&job, &uplo, &n, v.data(), &n, w, &q, &lw, &iq, &li, &info);
  if (info)
    throw std::runtime_error("geometry eigh workspace failed");
  lw = int64_t(q);
  li = iq;
  Eigen::VectorXd work(lw);
  Eigen::Matrix<int64_t, Eigen::Dynamic, 1> iwork(li);
  scipy_dsyevd_64_(&job, &uplo, &n, v.data(), &n, w, work.data(), &lw,
                   iwork.data(), &li, &info);
  if (info)
    throw std::runtime_error("geometry eigh failed");
  return v.col(2);
#else
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> e(a);
  if (e.info() != Eigen::Success)
    throw std::runtime_error("geometry eigh failed");
  return e.eigenvectors().col(2);
#endif
}
} // namespace htmr::emr::geometry_backend
