#include "umr/robot_xml.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>

namespace fs = std::filesystem;
void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
std::string read(const fs::path &p) {
  std::ifstream f(p);
  return {std::istreambuf_iterator<char>(f), {}};
}
int main(int argc, char **argv) {
  try {
    if (argc != 4) return 2;
    fs::path input = fs::absolute(argv[1]), output = fs::absolute(argv[2]);
    std::string mode = argv[3];
    if (mode == "setup") {
      fs::create_directories(input);
      std::ofstream(input / "robot.xml") << "<mujoco><compiler meshdir=\"meshes\" /><include file=\"extra.xml\" /><asset><mesh name=\"m\" file=\"part.stl\" /></asset><worldbody><body name=\"base\" /></worldbody></mujoco>";
      std::ofstream(input / "extra.xml") << "<mujoco />";
      fs::create_directories(input / "meshes");
      std::ofstream(input / "meshes/part.stl") << "fixture";
      return 0;
    }
    unsetenv("UMR_GENERATED_MJCF_DIR");
    fs::create_directories(output);
    auto args = umr::Value::object();
    args.set("robot_xml", umr::Value::string((input / "robot.xml").string()));
    args.set("out", umr::Value::string((output / "motion.npz").string()));
    args.set("config_data", umr::parse_json("{\"robot\":{\"name\":\"test\",\"xml\":\"robot.xml\",\"root_body\":\"base\"}}"));
    if (mode == "relative") {
      fs::current_path(input);
      args.set("robot_xml", umr::Value::string("robot.xml"));
    }
    const auto original = read(input / "robot.xml");
    if (mode == "explicit" || mode == "explicit-fail")
      setenv("UMR_GENERATED_MJCF_DIR", (mode == "explicit" ? output / "generated" : input / "blocked").c_str(), 1);
    if (mode == "disabled") args.set("force_no_floating_root", umr::Value::logical(true));
    fs::path result;
    try {
      result = umr::prepare_robot_xml(args, input);
      require(mode != "explicit-fail", "explicit invalid directory silently fell back");
    } catch (const std::exception &e) {
      if (mode != "explicit-fail") throw;
      require(std::string(e.what()).find("MJCF") != std::string::npos, "write failure lacks MJCF context");
      std::cout << "PASS explicit readonly destination rejected: " << e.what() << '\n';
      return 0;
    }
    if (mode == "disabled") {
      require(result == input / "robot.xml", "disabled path changed");
      std::cout << "PASS disabled bypass\n";
      return 0;
    }
    const auto expected = (mode == "writable" || mode == "relative") ? input / "motion.floating_mjcf.xml" :
      mode == "explicit" ? output / "generated/motion.floating_mjcf.xml" : output / "motion.floating_mjcf.xml";
    require(fs::absolute(result) == expected, "generated path mismatch");
    auto xml = read(result);
    require(xml.find("<freejoint name=\"test_float_root_freejoint\" />") != std::string::npos, "freejoint missing");
    require(xml.find((input / "meshes/part.stl").string()) != std::string::npos, "mesh source resolution changed");
    require(xml.find((mode == "writable" || mode == "relative") ? "file=\"extra.xml\"" : (input / "extra.xml").string()) != std::string::npos, "include no longer resolves after relocation");
    require(original == read(input / "robot.xml"), "source XML modified");
    std::cout << "PASS " << mode << ": " << result << '\n';
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
