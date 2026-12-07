#include "umr/aten_runtime.hpp"
#include <cerrno>
#include <cfenv>
#include <cstring>
#include <mutex>
#include <stdexcept>
#if defined(__linux__) && defined(__x86_64__)
#include <dlfcn.h>
#endif

namespace umr {
void initialize_aten_runtime() {
#if defined(__linux__) && defined(__x86_64__)
  // The pinned Torch exports the LP64 VML ABI. Resolve the host provider,
  // never the project's independent MKL namespace. A non-MKL ATen has no
  // such entry points and needs no VML dispatch initialization.
  void* sin_symbol = dlsym(RTLD_DEFAULT, "vmdSin");
  void* cos_symbol = dlsym(RTLD_DEFAULT, "vmdCos");
  if (!sin_symbol && !cos_symbol) return;
  Dl_info sin_info{}, cos_info{};
  if (!sin_symbol || !cos_symbol || !dladdr(sin_symbol, &sin_info) ||
      !dladdr(cos_symbol, &cos_info) ||
      sin_info.dli_fbase != cos_info.dli_fbase || !sin_info.dli_fname)
    throw std::runtime_error("ATen VML initialization: inconsistent host providers");
  const char* basename = std::strrchr(sin_info.dli_fname, '/');
  basename = basename ? basename + 1 : sin_info.dli_fname;
  if (std::strcmp(basename, "libtorch_cpu.so") != 0)
    throw std::runtime_error("ATen VML initialization: host provider is not libtorch_cpu.so");
  static std::once_flag once;
  std::call_once(once, [=] {
    // Cold parallel sin may dispatch EP fragments on this pinned Torch/MKL
    // build. Complete both dispatch initializations serially before any ATen
    // parallel kernel. Preserve the caller's FTZ/DAZ and error policy: MKL's
    // explicit FTZDAZ_OFF sticks even when vmlSetMode(FTZDAZ_CURRENT) follows.
    using Vml = void (*)(int, const double*, double*, long long);
    using GetMode = unsigned int (*)();
    using SetMode = unsigned int (*)(unsigned int);
    auto get_mode = reinterpret_cast<GetMode>(dlsym(RTLD_DEFAULT, "vmlGetMode"));
    auto set_mode = reinterpret_cast<SetMode>(dlsym(RTLD_DEFAULT, "vmlSetMode"));
    Dl_info get_info{}, set_info{};
    if (!get_mode || !set_mode || !dladdr(reinterpret_cast<void*>(get_mode), &get_info) ||
        !dladdr(reinterpret_cast<void*>(set_mode), &set_info) ||
        get_info.dli_fbase != sin_info.dli_fbase || set_info.dli_fbase != sin_info.dli_fbase)
      throw std::runtime_error("ATen VML initialization: mode provider differs from Torch");
    const int saved_errno = errno;
    fenv_t saved_environment;
    if (fegetenv(&saved_environment) != 0)
      throw std::runtime_error("ATen VML initialization: cannot preserve floating point environment");
    const auto saved_mode = get_mode();
    const long long mode = (saved_mode & ~0xfU) | 2U; // per-call HA
    const double x = .731;
    double y;
    reinterpret_cast<Vml>(sin_symbol)(1, &x, &y, mode);
    reinterpret_cast<Vml>(cos_symbol)(1, &x, &y, mode);
    set_mode(saved_mode);
    const int restored = fesetenv(&saved_environment);
    errno = saved_errno;
    if (restored != 0)
      throw std::runtime_error("ATen VML initialization: cannot restore floating point environment");
  });
#endif
}
}
