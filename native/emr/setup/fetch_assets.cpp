#include "emr/config/registry.hpp"
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace htmr::emr::setup {
EmrRoots setup_roots();
std::string sha256(const std::filesystem::path &);
namespace fetch_detail {
namespace fs = std::filesystem;
struct Group {
  std::string name, repo, commit, license;
  std::vector<std::pair<std::string, std::string>> items;
};
const std::vector<Group> groups = {
    {"sharpa_wave",
     "https://github.com/sharpa-robotics/sharpa-urdf-usd-xml",
     "0d19cac602f46456b819e4b6a2c09a74982c9a3e",
     "Apache-2.0",
     {{"robots/sharpa_wave", "wave_01/right_sharpa_wave"}}},
    {"unitree_ros",
     "https://github.com/unitreerobotics/unitree_ros",
     "38a9b00ecbff0b70e85a7627eb9c65db9a2341f7",
     "BSD-3-Clause",
     {{"robots/unitree_g1", "robots/g1_description"},
      {"robots/unitree_h2", "robots/h2_description"},
      {"robots/unitree_dex5", "robots/dexterous_hand_description/dex5_1"}}}};
const std::string sharpa_hash =
    "7a9ab7f824482d23765b2da40b7e96fc605e7e70eda4615a5ca51fea88afb845";
struct Temporary {
  fs::path path;
  Temporary() {
    std::string pattern =
        (fs::temp_directory_path() / "emr-fetch-XXXXXX").string();
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back(0);
    char *p = mkdtemp(buffer.data());
    if (!p)
      throw std::runtime_error("cannot create fetch temporary directory");
    path = p;
  }
  ~Temporary() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
  Temporary(const Temporary &) = delete;
};
std::string read(const fs::path &p) {
  std::ifstream f(p, std::ios::binary);
  if (!f)
    throw std::runtime_error("cannot read " + p.string());
  return {std::istreambuf_iterator<char>(f), {}};
}
void write(const fs::path &p, const std::string &text) {
  std::ofstream f(p);
  f << text;
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
}
// Execute native git directly: no shell expansion and no Python subprocess.
std::string run(const std::vector<std::string> &args,
                const fs::path &cwd = {}) {
  Temporary tmp;
  fs::path output = tmp.path / "stdout", errors = tmp.path / "stderr";
  std::vector<char *> argv;
  for (const auto &s : args)
    argv.push_back(const_cast<char *>(s.c_str()));
  argv.push_back(nullptr);
  pid_t child = fork();
  if (child < 0)
    throw std::runtime_error("cannot fork git");
  if (!child) {
    if ((!cwd.empty() && chdir(cwd.c_str())) ||
        !freopen(output.c_str(), "w", stdout) ||
        !freopen(errors.c_str(), "w", stderr))
      _exit(127);
    execvp(argv[0], argv.data());
    _exit(127);
  }
  int status = 0;
  while (waitpid(child, &status, 0) < 0) {
    if (errno != EINTR)
      throw std::runtime_error("cannot wait for git");
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status))
    throw std::runtime_error("git command failed: " + read(errors));
  auto result = read(output);
  while (!result.empty() &&
         std::isspace(static_cast<unsigned char>(result.back())))
    result.pop_back();
  return result;
}
void remove_entry(const fs::path &p) {
  if (fs::is_symlink(p) || fs::is_regular_file(p))
    fs::remove(p);
  else if (fs::exists(p))
    fs::remove_all(p);
}
void relative_link(const fs::path &target, const fs::path &link,
                   const fs::path &root, bool force) {
  if (fs::is_symlink(link) || fs::exists(link)) {
    if (!force) {
      std::cout << "  keep "
                << link.lexically_relative(root.parent_path()).generic_string()
                << " (exists; --force replaces it)\n";
      return;
    }
    // Do not delete the source when a caller points --link-from at the
    // destination.
    if (fs::exists(link) && fs::exists(target) &&
        fs::equivalent(link, target) && !fs::is_symlink(link))
      throw std::invalid_argument(
          "refusing to replace local source with a link to itself: " +
          link.string());
    remove_entry(link);
  }
  fs::create_directories(link.parent_path());
  auto rel = fs::absolute(target).lexically_normal().lexically_relative(
      fs::canonical(link.parent_path()));
  fs::create_symlink(rel, link);
  std::cout << "  link " << link.lexically_relative(root).generic_string()
            << " -> " << rel.generic_string() << '\n';
}
using Local = std::vector<std::pair<std::string, fs::path>>;
std::optional<Local> find_local(const Group &g,
                                const std::vector<fs::path> &sources) {
  for (const auto &src : sources) {
    Local found;
    for (const auto &[dst, upstream] : g.items) {
      for (const auto &candidate : {src / dst, src / upstream})
        if (fs::exists(candidate)) {
          found.emplace_back(dst, candidate);
          break;
        }
    }
    if (found.size() != g.items.size())
      continue;
    if (g.name == "unitree_ros" && fs::exists(src / ".git")) {
      auto head = run({"git", "-C", src.string(), "rev-parse", "HEAD"});
      if (head != g.commit)
        std::cout << "  note: " << src.filename().string() << " is at "
                  << head.substr(0, 12) << ", docs/ASSETS.md pins "
                  << g.commit.substr(0, 12) << '\n';
    }
    return found;
  }
  return std::nullopt;
}
void copy_preserving_time(const fs::path &from, const fs::path &to) {
  fs::copy_file(from, to, fs::copy_options::overwrite_existing);
  fs::last_write_time(to, fs::last_write_time(from));
}
void download_sharpa(const fs::path &root, bool force) {
  const auto &g = groups[0];
  auto dst = root / "robots/sharpa_wave";
  if (fs::exists(dst) && !force) {
    std::cout << "  keep robots/sharpa_wave (exists; --force replaces it)\n";
    return;
  }
  Temporary tmp;
  auto src = tmp.path / "src";
  run({"git", "clone", "--quiet", "--filter=blob:none", "--no-checkout", g.repo,
       src.string()});
  run({"git", "checkout", "--quiet", g.commit}, src);
  remove_entry(dst);
  for (const auto &side : {std::string("right"), std::string("left")}) {
    auto hand = src / "wave_01" / (side + "_sharpa_wave");
    auto urdf = hand / (side + "_sharpa_wave.urdf");
    auto out = side == "right" ? dst : dst / "left";
    fs::create_directories(out / "meshes");
    copy_preserving_time(urdf, out / urdf.filename());
    auto text = read(urdf);
    std::regex pattern("meshes/[^\"]*");
    std::set<std::string> meshes;
    for (auto i = std::sregex_iterator(text.begin(), text.end(), pattern);
         i != std::sregex_iterator(); ++i)
      meshes.insert(i->str());
    for (const auto &mesh : meshes)
      copy_preserving_time(hand / mesh, out / mesh);
  }
  for (const auto *name : {"LICENSE.txt", "NOTICE.txt"})
    copy_preserving_time(src / name, dst / name);
  write(dst / "SOURCE.txt",
        "Source: " + g.repo.substr(8) +
            " (wave_01/right_sharpa_wave, wave_01/left_sharpa_wave)\nCommit: " +
            g.commit + "\nLicense: " + g.license +
            " (see LICENSE.txt, NOTICE.txt)\nOnly the meshes referenced by "
            "right_sharpa_wave.urdf and left_sharpa_wave.urdf are kept.\n");
  std::cout << "  fetched robots/sharpa_wave\n";
}
void download_unitree(const fs::path &root, bool force) {
  const auto &g = groups[1];
  Local todo;
  for (const auto &[dst, src] : g.items)
    if (force || !fs::exists(root / dst))
      todo.emplace_back(dst, src);
  if (todo.empty()) {
    std::cout << "  keep robots/unitree_* (exist; --force replaces them)\n";
    return;
  }
  Temporary tmp;
  auto src = tmp.path / "src";
  run({"git", "clone", "--quiet", "--filter=blob:none", "--no-checkout",
       "--sparse", g.repo, src.string()});
  std::vector<std::string> args = {"git", "sparse-checkout", "set"};
  for (const auto &item : todo)
    args.push_back(item.second.generic_string());
  run(args, src);
  run({"git", "checkout", "--quiet", g.commit}, src);
  for (const auto &[d, u] : todo) {
    auto dst = root / d;
    remove_entry(dst);
    fs::create_directories(dst.parent_path());
    fs::copy(src / u, dst, fs::copy_options::recursive);
    copy_preserving_time(src / "LICENSE", dst / "LICENSE");
    write(dst / "SOURCE.txt",
          "Source: " + g.repo.substr(8) + " (" + u.generic_string() +
              ")\nCommit: " + g.commit + "\nLicense: " + g.license +
              " (see LICENSE)\n");
    std::cout << "  fetched " << d << '\n';
  }
}
bool check(const fs::path &root) {
  auto urdf = root / "robots/sharpa_wave/right_sharpa_wave.urdf";
  if (!fs::is_regular_file(urdf)) {
    std::cout << "  missing robots/sharpa_wave/right_sharpa_wave.urdf\n";
    return false;
  }
  bool ok = sha256(urdf) == sharpa_hash;
  std::cout << "  robots/sharpa_wave/right_sharpa_wave.urdf: "
            << (ok ? "ok" : "CHECKSUM MISMATCH") << '\n';
  return ok;
}
struct Options {
  std::vector<std::string> selected = {"sharpa_wave", "unitree_ros"};
  std::vector<fs::path> sources;
  bool force = false, no_download = false, check = false, help = false;
};
Options parse(int argc, char **argv) {
  Options o;
  auto option = [](const std::string &s) { return s.starts_with("-"); };
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], value;
    auto eq = key.find('=');
    bool attached = eq != std::string::npos;
    if (attached) {
      value = key.substr(eq + 1);
      key.resize(eq);
    }
    if (key == "--groups") {
      o.selected.clear();
      if (attached)
        o.selected.push_back(value);
      else
        while (i + 1 < argc && !option(argv[i + 1]))
          o.selected.emplace_back(argv[++i]);
      if (o.selected.empty())
        throw std::invalid_argument("--groups requires at least one group");
      for (const auto &g : o.selected)
        if (g != "sharpa_wave" && g != "unitree_ros")
          throw std::invalid_argument("invalid group: " + g);
    } else if (key == "--link-from") {
      if (!attached) {
        if (i + 1 >= argc || option(argv[i + 1]))
          throw std::invalid_argument("missing value for --link-from");
        value = argv[++i];
      }
      o.sources.push_back(fs::absolute(value).lexically_normal());
    } else {
      if (attached)
        throw std::invalid_argument(key + " does not take a value");
      if (key == "--force")
        o.force = true;
      else if (key == "--no-download")
        o.no_download = true;
      else if (key == "--check")
        o.check = true;
      else if (key == "--help" || key == "-h") {
        o.help = true;
        return o;
      } else
        throw std::invalid_argument("unrecognized argument: " + key);
    }
  }
  return o;
}
} // namespace fetch_detail
int fetch_assets_main(int argc, char **argv) {
  using namespace fetch_detail;
  try {
    auto o = parse(argc, argv);
    if (o.help) {
      std::cout
          << "Fetch pinned robot assets into EMR_ASSETS_DIR.\n--groups "
             "{sharpa_wave,unitree_ros} [...] (default: both)\n--link-from DIR "
             "(repeatable; relative to current directory)\n--no-download (skip "
             "missing local groups) --force --check\n";
      return 0;
    }
    auto root = setup_roots().assets;
    fs::create_directories(root);
    for (const auto &name : o.selected) {
      std::cout << '[' << name << "]\n";
      const auto &g = groups[name == "sharpa_wave" ? 0 : 1];
      auto local = find_local(g, o.sources);
      if (local)
        for (const auto &[dst, src] : *local)
          relative_link(src, root / dst, root, o.force);
      else if (o.no_download)
        std::cout << "  no local copy found; skipped (--no-download)\n";
      else if (name == "sharpa_wave")
        download_sharpa(root, o.force);
      else
        download_unitree(root, o.force);
    }
    if (o.check && std::find(o.selected.begin(), o.selected.end(),
                             "sharpa_wave") != o.selected.end())
      return check(root) ? 0 : 1;
    return 0;
  } catch (const std::invalid_argument &e) {
    std::cerr << "fetch_assets: " << e.what() << '\n';
    return 2;
  } catch (const std::exception &e) {
    std::cerr << "fetch_assets: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::setup
