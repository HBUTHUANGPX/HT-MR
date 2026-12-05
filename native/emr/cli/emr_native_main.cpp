#include <filesystem>
#include <array>
#include <iostream>
#include <string>
#include <vector>
#include <unistd.h>
#include <sys/wait.h>

#include <cerrno>
#include <cstring>
namespace {
void usage(std::ostream& out) {
  out << "emr-native 2.0\n"
      << "Usage: emr-native <group> <command> [options]\n\n"
      << "Groups:\n"
      << "  retarget locomotion   Native SMPL-X/SOMA locomotion retargeting\n"
      << "  retarget dexterous    Native hand retargeting\n"
      << "  retarget hoi          Native hand/object retargeting\n"
      << "  eval ...              Native evaluation commands\n"
      << "  visualize ...         Native CPU visualization commands\n"
      << "  setup ...             Native asset/setup commands\n"
      << "  data ...              Native data conversion commands\n"
      << "\nLegacy runners remain available as htmr-emr-retarget, "
      << "htmr-emr-hand-retarget, and htmr-emr-hoi-retarget.\n";
}

std::filesystem::path sibling_runner(const char* argv0, const std::string& name) {
  std::error_code ec;
  auto p = std::filesystem::absolute(argv0, ec);
  if (!ec) {
    const std::array<std::filesystem::path, 4> candidates = {
      p.parent_path() / name,
      p.parent_path() / "locomotion" / name,
      p.parent_path() / "dexterous" / name,
      p.parent_path() / "hoi" / name};
    for (const auto& candidate : candidates)
      if (std::filesystem::exists(candidate, ec)) return candidate;
  }
  return name;
}

int run_runner(const std::filesystem::path& runner, int argc, char** argv, int first) {
  std::vector<std::string> args;
  args.push_back(runner.string());
  for (int i = first; i < argc; ++i) args.emplace_back(argv[i]);
  std::vector<char*> raw;
  raw.reserve(args.size() + 1);
  for (auto& arg : args) raw.push_back(arg.data());
  raw.push_back(nullptr);
  execv(raw[0], raw.data());
  std::cerr << "emr-native: cannot execute " << runner << ": " << strerror(errno) << '\n';
  return 127;
}
}

int main(int argc, char** argv) {
  if (argc == 1 || (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h"))) {
    usage(std::cout); return argc == 1 ? 2 : 0;
  }
  if (std::string(argv[1]) == "--version") { std::cout << "2.0\n"; return 0; }
  if (argc < 3) { usage(std::cerr); return 2; }
  const std::string group = argv[1], command = argv[2];
  if (group != "retarget") {
    std::cerr << "emr-native: command group '" << group << "' is not built in this release yet\n";
    return 2;
  }
  std::string runner;
  if (command == "locomotion") runner = "htmr-emr-retarget";
  else if (command == "dexterous") runner = "htmr-emr-hand-retarget";
  else if (command == "hoi") runner = "htmr-emr-hoi-retarget";
  else { std::cerr << "emr-native: unknown retarget command: " << command << '\n'; return 2; }
  return run_runner(sibling_runner(argv[0], runner), argc, argv, 3);
}
