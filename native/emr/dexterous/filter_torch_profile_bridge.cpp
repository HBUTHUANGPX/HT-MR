#include <cstring>
#include <dlfcn.h>
#include <mkl_service.h>
#include <mkl_vml.h>
extern "C" {
__attribute__((visibility("default"))) const char *
htmr_filter_bridge_version() {
  static char version[256];
  MKL_Get_Version_String(version, 256);
  return version;
}
__attribute__((visibility("default"))) const char *
htmr_filter_bridge_provider(int op) {
  Dl_info info{};
  void *p = op == 0 ? reinterpret_cast<void *>(&vmdSqrt)
                    : reinterpret_cast<void *>(&MKL_Get_Version_String);
  return dladdr(p, &info) ? info.dli_fname : nullptr;
}
__attribute__((visibility("default"))) double
htmr_filter_bridge_sqrt(double x) {
  double y;
  constexpr auto mode = VML_HA | VML_FTZDAZ_OFF | VML_ERRMODE_IGNORE;
  vmdSqrt(1, &x, &y, mode);
  return y;
}
}
