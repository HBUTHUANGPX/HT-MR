#include "common/runtime_library.hpp"
// Preserve the pinned SciPy BLAS's private lookup scope. Its exported kernel
// names overlap with NumPy's ILP64 OpenBLAS despite the scipy_ API prefix.
#include <cstdlib>
#include <dlfcn.h>
#include <filesystem>
#include <stdexcept>
#include <string>
namespace {
void *library() {
  static void *handle=[] {
    const auto path=htmr::runtime::library("umr-scipy","UMR_SCIPY_BLAS_LIBRARY");
    auto result=dlopen(path.c_str(),RTLD_NOW|RTLD_LOCAL|RTLD_DEEPBIND);
    if(!result)
      throw std::runtime_error("Cannot load pinned SciPy BLAS: "+std::string(dlerror()));
    return result;
  }();
  // Keep the handle alive through process teardown, like a linked dependency.
  return handle;
}
template<class T>T symbol(const char *name) {
  auto result=dlsym(library(),name);
  if(!result)throw std::runtime_error("Pinned SciPy BLAS is missing "+std::string(name));
  return reinterpret_cast<T>(result);
}
}
extern "C" {
void umr_scipy_dpbsv_(const char *uplo, const int *n, const int *kd,
    const int *nrhs, double *ab, const int *ldab, double *b,
    const int *ldb, int *info) {
  static auto fn=symbol<decltype(&umr_scipy_dpbsv_)>("scipy_dpbsv_");
  fn(uplo,n,kd,nrhs,ab,ldab,b,ldb,info);
}
void scipy_dgemm_(const char *ta,const char *tb,const int *m,const int *n,
                  const int *k,const double *alpha,const double *a,const int *lda,
                  const double *b,const int *ldb,const double *beta,double *c,const int *ldc) {
  static auto fn=symbol<decltype(&scipy_dgemm_)>("scipy_dgemm_");
  fn(ta,tb,m,n,k,alpha,a,lda,b,ldb,beta,c,ldc);
}
void scipy_dgemv_(const char *trans,const int *m,const int *n,const double *alpha,
                  const double *a,const int *lda,const double *x,const int *incx,
                  const double *beta,double *y,const int *incy) {
  static auto fn=symbol<decltype(&scipy_dgemv_)>("scipy_dgemv_");
  fn(trans,m,n,alpha,a,lda,x,incx,beta,y,incy);
}
void scipy_dtrsm_(const char *side,const char *uplo,const char *trans,const char *diag,
                  const int *m,const int *n,const double *alpha,const double *a,
                  const int *lda,double *b,const int *ldb) {
  static auto fn=symbol<decltype(&scipy_dtrsm_)>("scipy_dtrsm_");
  fn(side,uplo,trans,diag,m,n,alpha,a,lda,b,ldb);
}
void scipy_dtrsv_(const char *uplo,const char *trans,const char *diag,const int *n,
                  const double *a,const int *lda,double *x,const int *incx) {
  static auto fn=symbol<decltype(&scipy_dtrsv_)>("scipy_dtrsv_");
  fn(uplo,trans,diag,n,a,lda,x,incx);
}
}
