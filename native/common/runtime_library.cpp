#include "common/runtime_library.hpp"

#include <openssl/evp.h>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#else
#include <link.h>
#endif

#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "common/platform.hpp"
// Populated by the build/packaging finalizer AFTER ELF RPATH rewriting. The
// manifest cannot authorize different bytes without changing this executable.
extern "C" {
#ifdef __APPLE__
__attribute__((used, section("__DATA,__htmr_sha"), visibility("hidden")))
#else
__attribute__((used, section(".htmr_sha"), visibility("hidden")))
#endif
char htmr_runtime_manifest_sha[65] = "UNSEALED";
}
namespace htmr::runtime {
namespace {
std::string sha(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("runtime file missing: " + path.string());
  auto* ctx = EVP_MD_CTX_new();
  if (!ctx) throw std::runtime_error("runtime SHA allocation failed");
  struct Guard {
    EVP_MD_CTX* p;
    ~Guard() { EVP_MD_CTX_free(p); }
  } guard{ctx};
  if (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("runtime SHA init failed");
  std::array<char, 65536> chunk;
  while (file) {
    file.read(chunk.data(), chunk.size());
    if (EVP_DigestUpdate(ctx, chunk.data(), file.gcount()) != 1)
      throw std::runtime_error("runtime SHA update failed");
  }
  if (!file.eof()) throw std::runtime_error("runtime SHA read failed");
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned size = 0;
  if (EVP_DigestFinal_ex(ctx, digest, &size) != 1 || size != 32)
    throw std::runtime_error("runtime SHA final failed");
  std::ostringstream out;
  for (unsigned i = 0; i < size; ++i)
    out << std::hex << std::setw(2) << std::setfill('0') << unsigned(digest[i]);
  return out.str();
}
std::filesystem::path current_executable() {
  return htmr::common::executable_path();
}
struct Entry {
  std::string hash;
  std::filesystem::path path;
};
const std::map<std::string, Entry>& entries() {
  static const auto result = [] {
    const auto exe = current_executable();
    const auto manifest = std::filesystem::path(exe.string() + ".runtime");
    if (std::string(htmr_runtime_manifest_sha, 64) != sha(manifest))
      throw std::runtime_error("runtime manifest SHA256 mismatch: " + manifest.string());
    std::map<std::string, Entry> out;
    std::ifstream in(manifest);
    std::string line;
    while (std::getline(in, line)) {
      const auto a = line.find('\t'), b = line.find('\t', a == std::string::npos ? a : a + 1);
      if (a == std::string::npos || b == std::string::npos || a == 0 || b - a != 65)
        throw std::runtime_error("malformed runtime manifest");
      const auto name = line.substr(0, a), hash = line.substr(a + 1, 64);
      std::filesystem::path path = line.substr(b + 1);
      if (path.is_absolute() || path.empty() ||
          hash.find_first_not_of("0123456789abcdef") != std::string::npos ||
          !out.emplace(name, Entry{hash, exe.parent_path() / path}).second)
        throw std::runtime_error("invalid runtime manifest entry");
    }
    return out;
  }();
  return result;
}
const Entry& entry(const std::string& name) {
  const auto& es = entries();
  auto it = es.find(name);
  if (it == es.end()) throw std::runtime_error("runtime identity not configured: " + name);
  return it->second;
}
}  // namespace
void verify(const std::string& identity, const std::filesystem::path& path) {
  if (sha(path) != entry(identity).hash)
    throw std::runtime_error("runtime SHA256 mismatch for " + identity + ": " + path.string());
}
std::filesystem::path library(const std::string& identity, const char* environment) {
  static const bool closure_checked = [] {
    verify_prefix("closure/");
    return true;
  }();
  (void)closure_checked;
  auto path = entry(identity).path;
  if (environment)
    if (const char* value = std::getenv(environment); value && *value) path = value;
  verify(identity, path);
  return std::filesystem::canonical(path);
}
void verify_prefix(const std::string& prefix) {
  for (const auto& [name, e] : entries())
    if (name.starts_with(prefix)) verify(name, e.path);
}
void verify_prefix_at(const std::string& prefix, const std::filesystem::path& directory) {
  bool found = false;
  for (const auto& [name, e] : entries())
    if (name.starts_with(prefix)) {
      verify(name, directory / name.substr(prefix.size()));
      found = true;
    }
  if (!found) throw std::runtime_error("runtime resource group not configured: " + prefix);
}
void verify_loaded(const std::string& identity) {
  const auto expected = library(identity);
  std::vector<std::filesystem::path> paths;
#ifdef __APPLE__
  const uint32_t count = _dyld_image_count();
  for (uint32_t i = 0; i < count; ++i) {
    if (const char* name = _dyld_get_image_name(i); name && *name) paths.emplace_back(name);
  }
#else
  dl_iterate_phdr(
      [](dl_phdr_info* info, size_t, void* data) {
        if (info->dlpi_name && *info->dlpi_name)
          static_cast<std::vector<std::filesystem::path>*>(data)->emplace_back(info->dlpi_name);
        return 0;
      },
      &paths);
#endif
  bool found = false;
  for (const auto& path : paths)
    if (path.filename() == expected.filename()) {
      verify(identity, path);
      found = true;
    }
  if (!found) throw std::runtime_error("runtime provider not loaded: " + identity);
}
void verify_all() {
  for (const auto& [name, e] : entries())
    verify(name, e.path);
}
bool configured(const std::string& identity) {
  const auto exe = current_executable();
  if (!std::filesystem::is_regular_file(exe.string() + ".runtime")) return false;
  return entries().contains(identity);
}
}  // namespace htmr::runtime
