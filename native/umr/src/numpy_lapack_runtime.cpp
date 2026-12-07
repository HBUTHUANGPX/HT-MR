#include "common/runtime_library.hpp"
#include <cstdint>
#include <cstdlib>
#include <dlfcn.h>
#include <link.h>
#include <filesystem>
#include <stdexcept>
#include <string>
namespace {
void *library() {
  static void *handle=[] {
    const auto path=htmr::runtime::library("umr-numpy","UMR_NUMPY_BLAS_LIBRARY");
    // NumPy is also linked for CBLAS. DEEPBIND on a second dlopen cannot
    // undo existing bindings to ATen/MKL; a fresh glibc namespace can.
    auto result=dlmopen(LM_ID_NEWLM,path.c_str(),RTLD_NOW|RTLD_LOCAL);
    if(!result)
      throw std::runtime_error("Cannot load pinned NumPy LAPACK: "+std::string(dlerror()));
    return result;
  }();
  return handle;
}
template<class T>T symbol(const char *name) {
  auto result=dlsym(library(),name);
  if(!result)throw std::runtime_error("Pinned NumPy LAPACK is missing "+std::string(name));
  return reinterpret_cast<T>(result);
}
}
extern "C" {
void umr_numpy_dgesdd_64_(const char *job,const int64_t *m,const int64_t *n,
    double *a,const int64_t *lda,double *s,double *u,const int64_t *ldu,
    double *vt,const int64_t *ldvt,double *work,const int64_t *lwork,
    int64_t *iwork,int64_t *info) {
  static auto fn=symbol<decltype(&umr_numpy_dgesdd_64_)>("dgesdd_64_");
  fn(job,m,n,a,lda,s,u,ldu,vt,ldvt,work,lwork,iwork,info);
}
void umr_numpy_dgesv_64_(const int64_t *n,const int64_t *nrhs,double *a,
    const int64_t *lda,int64_t *pivot,double *b,const int64_t *ldb,int64_t *info) {
  static auto fn=symbol<decltype(&umr_numpy_dgesv_64_)>("dgesv_64_");
  fn(n,nrhs,a,lda,pivot,b,ldb,info);
}
void umr_numpy_dgetrf_64_(const int64_t *m,const int64_t *n,double *a,
    const int64_t *lda,int64_t *pivot,int64_t *info) {
  static auto fn=symbol<decltype(&umr_numpy_dgetrf_64_)>("dgetrf_64_");
  fn(m,n,a,lda,pivot,info);
}
}
