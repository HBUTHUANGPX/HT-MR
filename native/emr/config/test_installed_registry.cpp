#include "registry.hpp"
#include "emr/data/roots.hpp"
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
#include <algorithm>
#include <cstdint>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace fs = std::filesystem;
using namespace htmr::emr;
namespace {
fs::path current_executable() {
#ifdef __APPLE__
  std::uint32_t sz = 0;
  _NSGetExecutablePath(nullptr, &sz);
  std::string buf(sz, '\0');
  if (_NSGetExecutablePath(buf.data(), &sz) != 0) {
    throw std::runtime_error("_NSGetExecutablePath failed");
  }
  return fs::canonical(buf.c_str());
#else
  return fs::canonical("/proc/self/exe");
#endif
}
void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
void child(const fs::path &prefix) {
  const auto installed = fs::canonical(prefix) / "share/htmr/configs/emr";
  require(current_executable() == fs::canonical(prefix / "bin/registry-probe"),
          "probe must be a real executable copy");
  require(emr_roots().config == installed, "installed config discovery");
  require(data::roots().config == installed, "data installed config discovery");
  for (auto &name : registered_dataset_manifests())
    require(fs::is_regular_file(dataset_manifest(emr_roots(), name)), "installed dataset");
  for (auto &name : registered_benchmarks())
    require(fs::is_regular_file(benchmark_config(emr_roots(), name)), "installed benchmark");

  auto explicit_root = prefix / "explicit";
  require(emr_roots(explicit_root).config == explicit_root / "configs/emr",
          "missing explicit package root remains authoritative");
  fs::create_directories(explicit_root / "configs/emr");
  require(data::roots(explicit_root).config == explicit_root / "configs/emr",
          "data explicit package root");
  require(setenv("HTMR_EMR_ROOT", explicit_root.c_str(), 1) == 0, "set root");
  require(data::roots().config == explicit_root / "configs/emr", "data root environment");
  require(setenv("EMR_CONFIG_DIR", "relative-config", 1) == 0, "set config");
  require(data::roots().config == explicit_root / "relative-config",
          "data relative config with environment package root");
  unsetenv("EMR_CONFIG_DIR");
  unsetenv("HTMR_EMR_ROOT");

  auto override = prefix / "override";
  fs::create_directories(override);
  require(setenv("EMR_CONFIG_DIR", override.c_str(), 1) == 0, "set config");
  require(emr_roots().config == override && emr_roots(explicit_root).config == override,
          "absolute config environment priority");
  require(data::roots().config == override, "data config environment priority");
  require(setenv("EMR_CONFIG_DIR", "relative-config", 1) == 0, "set relative config");
  require(emr_roots().config == fs::current_path() / "relative-config",
          "relative config cwd base");
  require(emr_roots(explicit_root).config == explicit_root / "relative-config",
          "relative config explicit package base");
  require(data::roots(explicit_root).config == explicit_root / "relative-config",
          "data relative config package base");
  require(setenv("EMR_CONFIG_DIR", "", 1) == 0, "set empty config");
  require(emr_roots().config == installed, "empty environment permits discovery");
  unsetenv("EMR_CONFIG_DIR");

  fs::create_directories("configs/emr");
  require(emr_roots().config == fs::current_path() / "configs/emr", "cwd before installation");
  fs::remove_all("configs");
  fs::remove_all(installed);
  require(emr_roots().config == fs::current_path() / "configs/emr", "missing install fallback");
}
}
int main(int argc, char **argv) {
  try {
    if (argc == 3 && std::string(argv[1]) == "--probe") {
      child(argv[2]);
      return 0;
    }
    require(argc == 2, "source config directory required");
    char pattern[] = "/tmp/htmr-installed-registry-XXXXXX";
    auto temp = mkdtemp(pattern);
    require(temp != nullptr, "mkdtemp");
    struct Cleanup {
      fs::path path;
      ~Cleanup() { std::error_code ec; fs::remove_all(path, ec); }
    } cleanup{temp};
    const auto source_executable = current_executable();
    const auto source_manifest = fs::path(source_executable.string() + ".runtime");
    std::vector<fs::path> resources;
    int parent_depth = 0;
    const bool has_manifest = fs::is_regular_file(source_manifest);
#ifdef __linux__
    require(has_manifest, "sealed runtime manifest required");
#endif
    if (has_manifest) {
      std::ifstream manifest(source_manifest);
      require(bool(manifest), "sealed runtime manifest required");
      for (std::string line; std::getline(manifest, line);) {
        const auto a = line.find('\t');
        const auto b = line.find('\t', a == std::string::npos ? a : a + 1);
        require(a != std::string::npos && b != std::string::npos,
                "malformed runtime manifest");
        // runtime_entry verifies this group before entering main. Keep the
        // original sealed manifest byte-for-byte; never reseal or skip checks.
        if (!line.starts_with("resource/")) continue;
        fs::path relative = line.substr(b + 1);
        require(!relative.empty() && !relative.is_absolute(), "relative runtime resource required");
        int depth = 0;
        for (const auto &part : relative) {
          if (part == "..") --depth;
          else if (part != ".") ++depth;
          parent_depth = std::max(parent_depth, -depth);
        }
        resources.push_back(relative);
      }
      require(manifest.eof(), "read runtime manifest");
    }
    // Build manifests may reach source resources through several ../ levels.
    // Pad the temporary layout so every copied resource stays inside cleanup.
    auto prefix = fs::path(temp);
    for (int i = 0; i < parent_depth; ++i) prefix /= "layout";
    prefix /= "prefix";
    auto executable = prefix / "bin/registry-probe";
    auto cwd = fs::path(temp) / "unrelated-cwd";
    fs::create_directories(executable.parent_path());
    fs::create_directories(cwd);
    fs::create_directories(prefix / "share/htmr/configs");
    fs::copy_file(source_executable, executable);
    if (has_manifest) {
      fs::copy_file(source_manifest, executable.string() + ".runtime");
    }
    fs::copy(fs::absolute(argv[1]), prefix / "share/htmr/configs/emr",
             fs::copy_options::recursive);
    for (const auto &relative : resources) {
      const auto destination = (executable.parent_path() / relative).lexically_normal();
      fs::create_directories(destination.parent_path());
      fs::copy_file(source_executable.parent_path() / relative, destination,
                    fs::copy_options::overwrite_existing);
    }
    auto pid = fork();
    require(pid >= 0, "fork");
    if (pid == 0) {
      for (auto key : {"EMR_CONFIG_DIR", "HTMR_EMR_ROOT", "EMR_DATA_DIR",
                       "EMR_ASSETS_DIR", "EMR_OUTPUTS_DIR", "EMR_CACHE_DIR",
                       "EMR_THIRD_PARTY_DIR"})
        unsetenv(key);
      if (chdir(cwd.c_str()) != 0) _exit(126);
      execl(executable.c_str(), executable.c_str(), "--probe", prefix.c_str(),
            static_cast<char *>(nullptr));
      _exit(127);
    }
    int status = 0;
    pid_t waited;
    do { waited = waitpid(pid, &status, 0); } while (waited < 0 && errno == EINTR);
    require(waited == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0,
            "installed registry probe failed");
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
