#include "pipeline.hpp"
#include "emr/config/config.hpp"
#include "motion.hpp"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

template<class T> T read(std::istream& f) {
  T value; f.read(reinterpret_cast<char*>(&value), sizeof(value));
  if (!f) throw std::runtime_error("truncated prepared targets fixture");
  return value;
}
int main(int argc, char** argv) { try {
  using namespace htmr::emr;
  if (argc != 5) return 2; // repo, motion, body-model directory, expected
  const std::filesystem::path root = argv[1];
  std::ifstream config_file(root / "configs/emr/robots/unitree_g1.json");
  const auto robot = umr::parse_json(std::string(std::istreambuf_iterator<char>(config_file), {}));
  std::vector<std::string> names;
  for (const auto& [name, value] : robot.find("joint_to_child")->entries) names.push_back(name);
  const auto r = RobotKinematics::from_urdf((root / "native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf").string(), names);
  const auto motion = load_motion_npz(argv[2], argv[3]);
  const auto config = load_locomotion_config("locomotion/" + motion.human_model + "_to_unitree_g1.json", root / "configs/emr");
  const auto geometry = resolve_geometry_assets(r, config, robot, root / "configs/emr");
  const auto settings = configure_engine(r, config, robot, motion.fps, geometry);
  const auto options = configure_human_frames(motion, r, config, robot, settings);
  const auto frames = frames_from_human(motion, options);
  std::ifstream f(argv[4], std::ios::binary);
  if (read<uint32_t>(f) != 0x47545250) throw std::runtime_error("prepared targets fixture magic");
  if (read<uint32_t>(f) != frames.size()) throw std::runtime_error("prepared frame count");
  const auto targets = read<uint32_t>(f), contacts = read<uint32_t>(f);
  std::size_t values = 0, different = 0;
  double maximum = 0.;
  auto check = [&](double actual) {
    const double expected = read<double>(f); ++values;
    if (std::memcmp(&actual, &expected, 8)) {
      if (different++ < 10) std::cerr << "index=" << values - 1 << " got=" << std::hexfloat << actual << " expected=" << expected << '\n';
      maximum = std::max(maximum, std::abs(actual - expected));
    }
  };
  if (!options.clip) throw std::runtime_error("missing clip parameters");
  const auto& cp = *options.clip;
  for (double v : {cp.scale.leg, cp.scale.upper, cp.scale.drop, cp.human_leg, cp.human_upper, cp.human_ankle}) check(v);
  for (const auto& frame : frames) {
    if (frame.targets.size() != targets || frame.contact.size() != contacts || !frame.root_velocity)
      throw std::runtime_error("prepared target dimensions");
    for (const auto& target : frame.targets) {
      for (double v : target.position) check(v);
      for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) check(target.rotation(i, j));
    }
    for (double v : frame.contact) check(v);
    for (double v : *frame.root_velocity) check(v);
  }
  if (f.peek() != EOF) throw std::runtime_error("extra prepared targets fixture data");
  std::cout << frames.size() << " frames, " << values << " values, " << different << " different, max_abs=" << maximum << '\n';
  return different ? 1 : 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
