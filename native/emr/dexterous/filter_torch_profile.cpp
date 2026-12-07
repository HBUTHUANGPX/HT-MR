#include "common/runtime_library.hpp"
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "filter_torch_profile.hpp"
#include <dlfcn.h>
#include <filesystem>
#include <link.h>
#include <stdexcept>
#include <string>
// One retained namespace per process; no cross-namespace ownership or
// exceptions.
namespace {
struct Runtime {
 std::filesystem::path bridge_path,mkl_dir;
  void *handle;
  double (*sqrt_fn)(double);
  void audit() {
    link_map *map = nullptr;
    if (dlinfo(handle, RTLD_DI_LINKMAP, &map) != 0)
      throw std::runtime_error("missing namespace link map");
    while (map->l_prev)
      map = map->l_prev;
    int required = 0;
    for (; map; map = map->l_next) {
      std::filesystem::path p(map->l_name);
      auto name = p.filename().string();
      if (name.rfind("libmkl", 0) != 0)
        continue;
      p = std::filesystem::canonical(p);
      htmr::runtime::verify(name,p);
      if (p.parent_path() != mkl_dir)
        throw std::runtime_error("foreign MKL dependency: " + p.string());
      if (name == "libmkl_intel_lp64.so.2" ||
          name == "libmkl_sequential.so.2" || name == "libmkl_core.so.2")
        ++required;
      if (name.find("thread") != std::string::npos ||
          name == "libmkl_rt.so.2" || name.find("ilp64") != std::string::npos)
        throw std::runtime_error("unexpected MKL component: " + name);
    }
    if (required != 3)
      throw std::runtime_error("incomplete pinned MKL namespace");
  }

  Runtime() {
  htmr::runtime::verify_prefix("libmkl");
  bridge_path=htmr::runtime::library("htmr-emr-filter-torch-bridge","HTMR_FILTER_MKL_BRIDGE");
  mkl_dir=htmr::runtime::library("libmkl_core.so.2").parent_path();
  for(const char* name: {"libmkl_intel_lp64.so.2","libmkl_sequential.so.2","libmkl_core.so.2"})
    (void)htmr::runtime::library(name);

    handle =
        dlmopen(LM_ID_NEWLM, bridge_path.c_str(), RTLD_LOCAL | RTLD_NOW);
    if (!handle)
      throw std::runtime_error(std::string("isolated MKL load: ") + dlerror());
    try {
      Lmid_t ns;
      if (dlinfo(handle, RTLD_DI_LMID, &ns) != 0 || ns == LM_ID_BASE)
        throw std::runtime_error("MKL namespace not isolated");
      audit();
      auto version = symbol<const char *(*)()>("htmr_filter_bridge_version");
      auto provider =
          symbol<const char *(*)(int)>("htmr_filter_bridge_provider");
      const std::string v = version();
      if (v.find("Version 2024.2-Product Build 20240605") == std::string::npos)
        throw std::runtime_error("MKL version mismatch: " + v);
      for (int i = 0; i < 2; i++) {
        const char *path = provider(i);
        if (!path)
          throw std::runtime_error("missing MKL provider");
        auto p = std::filesystem::canonical(path);
        if (p.parent_path() != mkl_dir)
          throw std::runtime_error("unexpected MKL provider: " + p.string());
      }
      sqrt_fn = symbol<double (*)(double)>("htmr_filter_bridge_sqrt");
      (void)sqrt_fn(.731);
      audit();
    } catch (...) {
      dlclose(handle);
      throw;
    }
  }
  template <class T> T symbol(const char *n) {
    dlerror();
    auto p = dlsym(handle, n);
    if (const char *e = dlerror())
      throw std::runtime_error(e);
    if (!p)
      throw std::runtime_error(n);
    return reinterpret_cast<T>(p);
  }
};
Runtime &filter_runtime() {
  static Runtime instance;
  return instance;
}
} // namespace
namespace htmr::emr::dexterous::detail {
double torch_scalar_sqrt(double x) { return filter_runtime().sqrt_fn(x); }
} // namespace htmr::emr::dexterous::detail
