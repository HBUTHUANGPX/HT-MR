#include "registry.hpp"
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace htmr::emr {
namespace {
std::filesystem::path self_executable_path() {
  namespace fs = std::filesystem;
  std::error_code ec;
#ifdef __APPLE__
  std::uint32_t sz = 0;
  _NSGetExecutablePath(nullptr, &sz);
  std::string buf(sz, '\0');
  if (_NSGetExecutablePath(buf.data(), &sz) == 0) {
    auto p = fs::canonical(buf.c_str(), ec);
    if (!ec) return p;
  }
#else
  auto p = fs::read_symlink("/proc/self/exe", ec);
  if (!ec) return p;
#endif
  return {};
}
std::filesystem::path env_or(std::string_view key, const std::filesystem::path& fallback, const std::filesystem::path& package) {
  if (const char* p = std::getenv(std::string(key).c_str()); p && *p) {
    auto v = std::filesystem::path(p);
    return v.is_absolute() ? v : package / v;
  }
  return fallback;
}
std::filesystem::path checked(const std::filesystem::path& p) {
  if (!std::filesystem::exists(p)) throw std::runtime_error("EMR path does not exist: " + p.string());
  return p;
}
}
EmrRoots emr_roots(const std::filesystem::path& package_root) {
  auto pkg = package_root.empty() ? std::filesystem::current_path() : std::filesystem::absolute(package_root);
  auto fallback = pkg / "configs" / "emr";
  // Explicit package roots remain authoritative, including missing directories.
  // Discovery is read-only and never creates files in the installation tree.
  const char *config_env = std::getenv("EMR_CONFIG_DIR");
  std::error_code ec;
  if (!(config_env && *config_env) && package_root.empty() &&
      !std::filesystem::is_directory(fallback, ec)) {
    const auto exe = self_executable_path();
    if (!exe.empty()) {
      auto installed = (exe.parent_path() / "../share/htmr/configs/emr").lexically_normal();
      ec.clear();
      if (std::filesystem::is_directory(installed, ec) && !ec)
        fallback = installed;
    }
  }
  auto config = env_or("EMR_CONFIG_DIR", fallback, pkg);
  return {pkg, env_or("EMR_ASSETS_DIR", pkg / "assets", pkg), env_or("EMR_DATA_DIR", pkg / "data", pkg),
          env_or("EMR_CACHE_DIR", pkg / "cache", pkg), env_or("EMR_OUTPUTS_DIR", pkg / "outputs", pkg), config};
}
std::filesystem::path resolve_emr_config(const EmrRoots& r, std::string_view relative) {
  return checked(r.config / std::filesystem::path(relative));
}
std::filesystem::path resolve_emr_data(const EmrRoots& r, std::string_view relative) {
  auto direct = r.data / std::filesystem::path(relative);
  if (std::filesystem::path(relative).is_absolute() || std::filesystem::exists(direct)) return direct;
  for (auto top : {"datasets", "raw_datasets"}) {
    for (auto task : {"locomotion", "dexterous", "hoi"}) {
      auto candidate = r.data / top / task / std::filesystem::path(relative);
      if (std::filesystem::exists(candidate)) return candidate;
    }
  }
  return direct;
}
std::filesystem::path dataset_manifest(const EmrRoots& r, std::string_view name) {
  return resolve_emr_config(r, std::string("datasets/") + std::string(name) + ".json");
}
std::filesystem::path benchmark_config(const EmrRoots& r, std::string_view name) {
  return resolve_emr_config(r, std::string("benchmarks/") + std::string(name) + ".json");
}
std::vector<std::string> registered_dataset_manifests() {
  return {"arctic_s01_use", "grab_bimanual_s1", "grab_dev22", "grab_manifest", "hoi_arctic4", "hoi_bimanual4", "hoi_grab22", "hoi_humoto5", "hoi_small17", "hoi_smoke6", "hoi_tune4", "oakink2_sub48"};
}
std::vector<std::string> registered_benchmarks() {
  return {"100style_bench200", "100style_bench800", "100style_tune", "bones_seed_bench1200", "bones_seed_flat", "hoi_metrics", "lafan1_tune21", "lafan1_tune28", "lafan1_unitree33", "lafan1_unitree40"};
}
}
