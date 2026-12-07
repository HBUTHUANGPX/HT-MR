#include "common/runtime_library.hpp"
// EMR SciPy 1.18.1 profile: independent of UMR's provider and overrides.
// A separate ELF namespace prevents internal OpenBLAS symbol interposition.
#include <dlfcn.h>
#include <link.h>
#include <stdexcept>
#include <string>

extern "C" void htmr_emr_scipy_dpbsv_(const char *uplo, const int *n,
    const int *kd, const int *nrhs, double *ab, const int *ldab,
    double *b, const int *ldb, int *info) {
  static const auto fn=[] {
    // The absolute path is validated (including SHA256) at configure time.
    // Keep the namespace alive through teardown, as for a linked dependency.
    const auto path=htmr::runtime::library("emr-scipy","HTMR_EMR_SCIPY_BLAS_LIBRARY");
    void *handle=dlmopen(LM_ID_NEWLM, path.c_str(),
                        RTLD_NOW | RTLD_LOCAL);
    if(!handle)
      throw std::runtime_error("Cannot load EMR information SciPy BLAS: " +
                               std::string(dlerror()));
    auto entry=dlsym(handle, "scipy_dpbsv_");
    if(!entry)
      throw std::runtime_error("EMR information SciPy BLAS is missing scipy_dpbsv_");
    return reinterpret_cast<decltype(&htmr_emr_scipy_dpbsv_)>(entry);
  }();
  fn(uplo,n,kd,nrhs,ab,ldab,b,ldb,info);
}
