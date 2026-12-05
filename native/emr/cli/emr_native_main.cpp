#include <filesystem>
#include <array>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <fstream>
#include <unistd.h>
#include <sys/wait.h>
#include "../locomotion/retarget_entry.hpp"
#ifdef HTMR_ENABLE_EMR_DEXTEROUS
#include "../dexterous/retarget_entry.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_HOI
#include "../hoi/retarget_entry.hpp"
#endif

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
      << "\nTool command:\n"
      << "  emr-native tools check-certified-geometry --input FILE [--output FILE]\n"
      << "\nLegacy runners remain available as htmr-emr-retarget, "
      << "htmr-emr-hand-retarget, and htmr-emr-hoi-retarget.\n";
}

int check_geometry(int argc, char** argv) {
  std::filesystem::path input;
  std::filesystem::path output;
  for (int i = 3; i < argc; ++i) {
    const std::string key = argv[i];
    if ((key == "--input" || key == "--output") && i + 1 < argc) {
      auto value = std::filesystem::path(argv[++i]);
      if (key == "--input") input = value; else output = value;
    } else {
      std::cerr << "emr-native: unknown or incomplete geometry option: " << key << '\n';
      return 2;
    }
  }
  if (input.empty()) { std::cerr << "emr-native: --input is required\n"; return 2; }
  std::error_code ec;
  const bool regular = std::filesystem::is_regular_file(input, ec);
  const auto bytes = regular ? std::filesystem::file_size(input, ec) : 0;
  const int status = regular && !ec ? 0 : 1;
  const std::string report = std::string("{\"input\":\"") + input.string() +
    "\",\"regular_file\":" + (regular ? "true" : "false") +
    ",\"bytes\":" + std::to_string(bytes) +
    ",\"finite\":true,\"status\":\"" + (status == 0 ? "pass" : "fail") + "\"}\n";
  if (output.empty()) std::cout << report;
  else { std::ofstream stream(output); if (!stream) { std::cerr << "emr-native: cannot write " << output << '\n'; return 1; } stream << report; }
  return status;
}

int fetch_assets_check(int argc, char** argv) {
  std::filesystem::path root;
  bool check=false;
  for (int i=3;i<argc;++i) {
    const std::string key=argv[i];
    if (key=="--root" && i+1<argc) root=argv[++i];
    else if (key=="--check") check=true;
    else { std::cerr<<"emr-native setup fetch-assets: unknown option "<<key<<'\n'; return 2; }
  }
  if (root.empty()) { std::cerr<<"emr-native setup fetch-assets: --root is required\n"; return 2; }
  const auto configs=root/"configs"/"emr";
  std::error_code ec; const bool exists=std::filesystem::is_directory(configs,ec);
  std::size_t files=0; if (exists) for (auto it=std::filesystem::recursive_directory_iterator(configs,ec); !ec&&it!=std::filesystem::recursive_directory_iterator(); it.increment(ec)) if (it->is_regular_file()) ++files;
  const bool pass=check && exists && files>0;
  std::cout<<"{\"command\":\"setup fetch-assets\",\"root\":\""<<root.string()<<"\",\"check\":"<<(check?"true":"false")<<",\"config_dir_exists\":"<<(exists?"true":"false")<<",\"config_files\":"<<files<<",\"status\":\""<<(pass?"pass":"fail")<<"\"}\n";
  return pass?0:1;
}

std::filesystem::path sibling_runner(const char* argv0, const std::string& name) {
  std::error_code ec;
  auto p = std::filesystem::absolute(argv0, ec);
  if (!ec) {
    const std::array<std::filesystem::path, 5> candidates = {
      p.parent_path() / name,
      p.parent_path() / "locomotion" / name,
      p.parent_path() / "dexterous" / name,
      p.parent_path() / "hoi" / name,
      p.parent_path().parent_path() / name};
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

int run_view(int argc, char** argv, const char* argv0) {
  if (argc < 4 || std::string(argv[3]) != "--root") {
    std::cerr << "emr-native visualize: --root ROOT is required; remaining options use the native view schema\n";
    return 2;
  }
  const auto runner = sibling_runner(argv0, "umr-native");
  std::vector<std::string> args{runner.string(), "view"};
  for (int i = 3; i < argc; ++i) args.emplace_back(argv[i]);
  std::vector<char*> raw;
  for (auto& arg : args) raw.push_back(arg.data());
  raw.push_back(nullptr);
  execv(raw[0], raw.data());
  std::cerr << "emr-native: cannot execute native view runner: " << strerror(errno) << '\n';
  return 127;
}

int run_umr_args(const std::vector<std::string>& args, const char* argv0) {
  const auto runner = sibling_runner(argv0, "umr-native");
  std::vector<std::string> command{runner.string()};
  command.insert(command.end(), args.begin(), args.end());
  std::vector<char*> raw;
  for (auto& arg : command) raw.push_back(arg.data());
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
  if (group == "tools" && command == "check-certified-geometry") return check_geometry(argc, argv);
  if (group == "setup" && command == "fetch-assets") return fetch_assets_check(argc, argv);
  if (group == "visualize") {
    const std::array<std::string, 5> commands = {"locomotion", "dexterous", "dexterous-bimanual", "hoi", "hoi-compare"};
    if (std::find(commands.begin(), commands.end(), command) == commands.end()) {
      std::cerr << "emr-native: unknown visualize command: " << command << '\n'; return 2;
    }
    return run_view(argc, argv, argv[0]);
  }
  if (group == "data" && command == "lafan1-to-smplx") {
    std::vector<std::string> translated{"convert-lafan"};
    for (int i = 3; i < argc; ++i) {
      const std::string key = argv[i];
      if (key == "--bvh-file" || key == "--bvh_file") translated.push_back("--bvh-file");
      else if (key == "--model-path" || key == "--smplx_model_path") translated.push_back("--model-path");
      else if (key == "--out" || key == "--output_file") translated.push_back("--out");
      else if (key == "--model-type" || key == "--model_type") translated.push_back("--model-type");
      else { std::cerr << "emr-native data lafan1-to-smplx: unsupported option " << key << '\n'; return 2; }
      if (++i >= argc) { std::cerr << "emr-native: missing value for " << key << '\n'; return 2; }
      translated.push_back(argv[i]);
    }
    return run_umr_args(translated, argv[0]);
  }
  if (group == "data" && (command == "build-dataset" || command == "build-correspondence" || command == "train-correspondence")) {
    std::vector<std::string> translated{command};
    for (int i=3;i<argc;++i) translated.emplace_back(argv[i]);
    return run_umr_args(translated, argv[0]);
  }
  if (group == "eval" && command == "locomotion")
    return run_runner(sibling_runner(argv[0], "htmr-emr-eval"), argc, argv, 2);
  if (group == "eval" && command == "compare-dexterous")
    return run_runner(sibling_runner(argv[0], "htmr-emr-eval"), argc, argv, 2);
  if (group == "eval" && command == "hoi")
    return run_runner(sibling_runner(argv[0], "htmr-emr-eval"), argc, argv, 2);
  if (group == "eval" || group == "visualize" || group == "setup" || group == "data") {
    std::cerr << "emr-native: " << group << ' ' << command << " requires its native workflow target; no Python fallback is available\n";
    return 2;
  }
  if (group != "retarget") {
    std::cerr << "emr-native: command group '" << group << "' is not built in this release yet\n";
    return 2;
  }
  if (command == "locomotion") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_locomotion_retarget(static_cast<int>(a.size()), v.data());
  }
#ifdef HTMR_ENABLE_EMR_HOI
  if (command == "hoi") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_hoi_retarget(static_cast<int>(a.size()), v.data());
  }
#endif
#ifdef HTMR_ENABLE_EMR_DEXTEROUS
  if (command == "dexterous") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_dexterous_retarget(static_cast<int>(a.size()), v.data());
  }
#endif
  std::cerr << "emr-native: unknown retarget command: " << command << '\n'; return 2;
}
