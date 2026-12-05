// Standalone integration test: argv[1] is emr-native, optional argv[2] real
// assets. All writes stay in a unique temporary directory; no network is used.
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
namespace fs = std::filesystem;
void require(bool ok, const std::string &message) {
  if (!ok)
    throw std::runtime_error(message);
}
void put(const fs::path &p, const std::string &s) {
  fs::create_directories(p.parent_path());
  std::ofstream f(p);
  f << s;
  require(bool(f), "write fixture " + p.string());
}
std::string get(const fs::path &p) {
  std::ifstream f(p);
  require(bool(f), "read fixture " + p.string());
  return {std::istreambuf_iterator<char>(f), {}};
}
struct Workspace {
  fs::path path;
  Workspace() {
    auto s = (fs::temp_directory_path() / "emr-fetch-test-XXXXXX").string();
    std::vector<char> b(s.begin(), s.end());
    b.push_back(0);
    auto p = mkdtemp(b.data());
    require(p, "mkdtemp");
    path = p;
  }
  ~Workspace() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};
int invoke(const fs::path &exe, const fs::path &root,
           std::vector<std::string> flags) {
  std::vector<std::string> args = {exe.string(), "setup", "fetch-assets"};
  args.insert(args.end(), flags.begin(), flags.end());
  std::vector<char *> av;
  for (auto &s : args)
    av.push_back(s.data());
  av.push_back(nullptr);
  std::cout << "RUN EMR_ASSETS_DIR=" << root << ' ';
  for (auto &s : args)
    std::cout << '"' << s << "\" ";
  std::cout << std::endl;
  auto pid = fork();
  require(pid >= 0, "fork");
  if (!pid) {
    setenv("EMR_ASSETS_DIR", root.c_str(), 1);
    execv(exe.c_str(), av.data());
    _exit(127);
  }
  int status;
  while (waitpid(pid, &status, 0) < 0)
    require(errno == EINTR, "waitpid");
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128;
}
int main(int argc, char **argv) {
  try {
    require(argc == 2 || argc == 3,
            "usage: test_fetch_assets EMR_NATIVE [REAL_ASSETS_ROOT]");
    Workspace w;
    auto exe = fs::absolute(argv[1]);
    auto out = w.path / "output";
    require(invoke(exe, out, {"--no-download"}) == 0,
            "missing no-download must succeed");
    require(invoke(exe, out, {"--no-download", "--check"}) == 1,
            "missing checksum must fail");
    require(invoke(exe, out,
                   {"--groups", "unitree_ros", "--no-download", "--check"}) ==
                0,
            "unitree-only must not check SHARPA");
    for (auto flags :
         std::vector<std::vector<std::string>>{{"--groups"},
                                               {"--link-from", "--force"},
                                               {"--link-from", "-h"},
                                               {"--groups", "bad"},
                                               {"--force=yes"},
                                               {"--unknown"}}) {
      auto absent = w.path / "parser-must-not-create";
      require(invoke(exe, absent, flags) == 2,
              "parser must reject malformed flags");
      require(!fs::exists(absent), "parser error mutated output");
    }
    auto source = w.path / "source with spaces";
    auto hand = source / "robots/sharpa_wave";
    put(hand / "right_sharpa_wave.urdf", "bad hash fixture");
    put(hand / "SOURCE.txt", "original provenance\n");
    put(hand / "meshes/a", "mesh sentinel");
    auto provenance_time = fs::last_write_time(hand / "SOURCE.txt");
    auto target = out / "robots/sharpa_wave";
    auto linkargs =
        std::vector<std::string>{"--groups", "sharpa_wave", "--link-from",
                                 source.string(), "--no-download"};
    require(invoke(exe, out, linkargs) == 0, "local link failed");
    require(fs::is_symlink(target) && !fs::read_symlink(target).is_absolute() &&
                fs::equivalent(target, hand),
            "expected relative source link");
    auto checked = linkargs;
    checked.push_back("--check");
    require(invoke(exe, out, checked) == 1, "bad checksum must fail");
    auto other = w.path / "other/robots/sharpa_wave";
    put(other / "sentinel", "untouched");
    fs::remove(target);
    fs::create_directory_symlink(other, target);
    require(invoke(exe, out, linkargs) == 0 && fs::equivalent(target, other),
            "existing link must be kept");
    auto forced = linkargs;
    forced.push_back("--force");
    require(invoke(exe, out, forced) == 0 && fs::equivalent(target, hand),
            "force must replace link");
    require(get(other / "sentinel") == "untouched",
            "force mutated previous target");
    require(get(hand / "SOURCE.txt") == "original provenance\n" &&
                fs::last_write_time(hand / "SOURCE.txt") == provenance_time,
            "link rewrote SOURCE.txt");
    require(get(hand / "meshes/a") == "mesh sentinel",
            "link mutated source mesh");
    fs::remove(target);
    fs::create_symlink("missing", target);
    require(invoke(exe, out, linkargs) == 0 &&
                fs::read_symlink(target) == "missing",
            "broken link must be kept");
    require(invoke(exe, out, forced) == 0 && fs::equivalent(target, hand),
            "force must replace broken link");
    auto plain = w.path / "plain";
    put(plain / "robots/sharpa_wave/right_sharpa_wave.urdf", "plain");
    require(invoke(exe, w.path / "plain-out",
                   {"--groups=sharpa_wave", "--link-from=" + plain.string(),
                    "--no-download"}) == 0,
            "attached values failed");
    require(!fs::exists(plain / "robots/sharpa_wave/SOURCE.txt"),
            "link generated source provenance");
    auto partial = w.path / "partial";
    put(partial / "robots/unitree_g1/sentinel", "partial");
    auto up = w.path / "upstream";
    for (auto s : {"robots/g1_description", "robots/h2_description",
                   "robots/dexterous_hand_description/dex5_1"})
      put(up / s / "sentinel", "upstream");
    auto uout = w.path / "unitree-out";
    require(invoke(exe, uout,
                   {"--groups", "unitree_ros", "--link-from", partial.string(),
                    "--no-download"}) == 0 &&
                !fs::exists(uout / "robots"),
            "partial group must not be linked");
    require(invoke(exe, uout,
                   {"--groups", "unitree_ros", "--link-from", partial.string(),
                    "--link-from", up.string(), "--no-download"}) == 0,
            "repeated sources failed");
    for (auto s : {"unitree_g1", "unitree_h2", "unitree_dex5"})
      require(get(uout / "robots" / s / "sentinel") == "upstream",
              "group must come from complete source");
    if (argc == 3)
      require(invoke(exe, w.path / "real-out",
                     {"--groups", "sharpa_wave", "--link-from",
                      fs::absolute(argv[2]).string(), "--no-download",
                      "--check"}) == 0,
              "real SHARPA checksum failed");
    std::cout << "PASS fetch offline isolation controls"
              << (argc == 3 ? " including real checksum"
                            : " (real checksum not tested)")
              << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
}
