#pragma once
#include <filesystem>
#include <string>
#include <vector>

namespace htmr::emr {

struct EmrRoots {
  std::filesystem::path package;
  std::filesystem::path assets;
  std::filesystem::path data;
  std::filesystem::path cache;
  std::filesystem::path outputs;
  std::filesystem::path config;
};

// Config priority: EMR_CONFIG_DIR > explicit package_root > cwd configs/emr
// > executable-relative ../share/htmr/configs/emr (Linux /proc/self/exe).
// Relative environment paths remain relative to package_root (or cwd).
EmrRoots emr_roots(const std::filesystem::path& package_root = {});
std::filesystem::path resolve_emr_config(const EmrRoots&, std::string_view relative);
std::filesystem::path resolve_emr_data(const EmrRoots&, std::string_view relative);
std::filesystem::path dataset_manifest(const EmrRoots&, std::string_view name);
std::filesystem::path benchmark_config(const EmrRoots&, std::string_view name);
std::vector<std::string> registered_dataset_manifests();
std::vector<std::string> registered_benchmarks();

} // namespace htmr::emr
