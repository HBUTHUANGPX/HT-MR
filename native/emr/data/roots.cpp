#include "roots.hpp"
#include "emr/config/registry.hpp"
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>
namespace htmr::emr::data {
namespace fs = std::filesystem;
namespace {
fs::path expand(fs::path p) {
  auto s = p.string();
  if (s == "~" || s.starts_with("~/")) {
    if (auto h = std::getenv("HOME"))
      return fs::path(h) / s.substr(s.size() == 1 ? 1 : 2);
  }
  return p;
}
fs::path env(const char *key, fs::path fallback, const fs::path &repo) {
  auto v = std::getenv(key);
  if (!v || !*v)
    return fallback;
  auto p = expand(v);
  return p.is_absolute() ? p : repo / p;
}
} // namespace
Roots roots(const fs::path &repository) {
  fs::path repo = repository;
  if (repo.empty()) {
#ifdef HTMR_EMR_SOURCE_ROOT
    repo = HTMR_EMR_SOURCE_ROOT;
#else
    repo = fs::path(__FILE__)
               .parent_path()
               .parent_path()
               .parent_path()
               .parent_path();
#endif
    repo = env("HTMR_EMR_ROOT", repo, fs::current_path());
  }
  // Do not turn the compiled source fallback into an explicit config override:
  // an installed binary must discover its own share tree first.
  auto config_package = repository;
  if (config_package.empty())
    config_package = env("HTMR_EMR_ROOT", {}, fs::current_path());
  auto registered = emr_roots(config_package);
  const char *config_env = std::getenv("EMR_CONFIG_DIR");
  if (config_package.empty() && config_env && *config_env)
    registered = emr_roots(repo);
  if (config_package.empty() && !(config_env && *config_env) &&
      !fs::is_directory(registered.config))
    registered = emr_roots(repo);
  Roots r;
  r.config = registered.config;
  r.repository = repo;
  r.data = env("EMR_DATA_DIR", repo / "data", repo);
  r.third_party = env("EMR_THIRD_PARTY_DIR", repo / "third_party", repo);
  r.raw = r.data / "raw_datasets/locomotion";
  r.datasets = r.data / "datasets/locomotion";
  r.body_models = r.data / "body_models";
  return r;
}
std::string rel(const fs::path &path, const Roots &r) {
  auto p = fs::absolute(path).lexically_normal();
  for (auto root : {r.data, r.repository}) {
    std::error_code ec;
    auto resolved = fs::weakly_canonical(root, ec);
    for (auto candidate : {fs::absolute(root).lexically_normal(), resolved}) {
      if (candidate.empty())
        continue;
      auto relative = p.lexically_relative(candidate);
      if (!relative.empty() && *relative.begin() != "..")
        return relative.generic_string();
    }
  }
  return p.filename().string();
}
std::string git_commit(const fs::path &path) {
  int fd[2];
  if (pipe(fd))
    return "unknown";
  auto pid = fork();
  if (pid == 0) {
    close(fd[0]);
    dup2(fd[1], STDOUT_FILENO);
    close(fd[1]);
    if (!freopen("/dev/null", "w", stderr))
      _exit(127);
    execlp("git", "git", "-C", path.c_str(), "rev-parse", "HEAD", nullptr);
    _exit(127);
  }
  close(fd[1]);
  if (pid < 0) {
    close(fd[0]);
    return "unknown";
  }
  std::string out;
  std::array<char, 256> b;
  ssize_t n;
  while ((n = read(fd[0], b.data(), b.size())) > 0)
    out.append(b.data(), n);
  close(fd[0]);
  int status = 0;
  pid_t waited;
  do {
    waited = waitpid(pid, &status, 0);
  } while (waited < 0 && errno == EINTR);
  if (waited < 0)
    return "unknown";
  if (!WIFEXITED(status) || WEXITSTATUS(status))
    return "unknown";
  while (!out.empty() && isspace(static_cast<unsigned char>(out.back())))
    out.pop_back();
  return out;
}
} // namespace htmr::emr::data
