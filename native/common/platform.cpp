#include "common/platform.hpp"

#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <system_error>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace htmr::common {

std::filesystem::path executable_path_or_empty() noexcept {
  namespace fs = std::filesystem;
  std::error_code ec;
#ifdef __APPLE__
  std::uint32_t sz = 0;
  _NSGetExecutablePath(nullptr, &sz);
  if (sz > 0) {
    std::string buf(sz, '\0');
    if (_NSGetExecutablePath(buf.data(), &sz) == 0) {
      fs::path p = fs::canonical(buf.c_str(), ec);
      if (!ec) return p;
    }
  }
#else
  fs::path p = fs::canonical("/proc/self/exe", ec);
  if (!ec) return p;
  ec.clear();
  p = fs::read_symlink("/proc/self/exe", ec);
  if (!ec) return p;
#endif
  return {};
}

std::filesystem::path executable_path() {
  std::filesystem::path p = executable_path_or_empty();
  if (p.empty()) {
    throw std::runtime_error("Cannot resolve current executable path");
  }
  return p;
}

const char* first_non_empty_env(std::initializer_list<const char*> keys) noexcept {
  for (const char* key : keys) {
    if (!key) continue;
    if (const char* val = std::getenv(key); val && *val != '\0') {
      return val;
    }
  }
  return nullptr;
}

std::filesystem::path resolve_env_path(std::initializer_list<const char*> keys,
                                       const std::filesystem::path& fallback,
                                       const std::filesystem::path& package_root) {
  if (const char* raw = first_non_empty_env(keys)) {
    std::filesystem::path p(raw);
    return p.is_absolute() ? p : (package_root / p);
  }
  return fallback;
}

}  // namespace htmr::common
