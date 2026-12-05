#include "no_slip.hpp"
#include "robot.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

template<class T> T read(std::istream& f) {
  T x; f.read(reinterpret_cast<char*>(&x), sizeof(x));
  if (!f) throw std::runtime_error("truncated NoSlip trajectory fixture");
  return x;
}
int main(int argc, char** argv) { try {
  using namespace htmr::emr;
  if (argc != 3) return 2; // kinematics fixtures, frozen trajectory
  const std::filesystem::path root = argv[1];
  std::ifstream names_file(root / "joint_order.txt");
  std::vector<std::string> names;
  for (std::string name; std::getline(names_file, name);) if (!name.empty()) names.push_back(name);
  const auto robot = RobotKinematics::from_urdf((root / "g1_29dof_rev_1_0.urdf").string(), names);
  std::ifstream f(argv[2], std::ios::binary);
  if (read<uint32_t>(f) != 0x3151534e) throw std::runtime_error("NoSlip trajectory fixture magic");
  const auto frames = read<uint32_t>(f), count = read<uint32_t>(f);
  const auto nq = read<uint32_t>(f), nv = read<uint32_t>(f);
  const auto feet = read<uint32_t>(f), rows = read<uint32_t>(f);
  if (nq != robot.nq() || nv != robot.nv()) throw std::runtime_error("robot shape mismatch");
  NoSlipOptions options;
  options.weight = read<double>(f); options.sigma = read<double>(f);
  options.plant_weight = read<double>(f); options.plant_gain = read<double>(f);
  options.plant_margin = read<double>(f); options.plant_sigma = read<double>(f);
  struct Point { std::string link; Eigen::Vector3d local; int foot; };
  std::vector<Point> specs;
  for (uint32_t i = 0; i < count; ++i) {
    const auto length = read<uint32_t>(f);
    std::string joint(length, '\0'); f.read(joint.data(), length);
    Point point;
    for (const auto& j : robot.joints()) if (j.name == joint) point.link = j.child;
    if (joint == "yaw_joint") point.link = robot.root_link();
    if (point.link.empty()) throw std::runtime_error("unknown joint " + joint);
    for (double& v : point.local) v = read<double>(f);
    point.foot = read<uint32_t>(f); specs.push_back(point);
  }
  std::array<std::size_t, 3> values{}, different{};
  std::array<double, 3> maximum{};
  const std::array<const char*, 3> fields{"J", "desired", "weight"};
  std::size_t different_frames = 0, printed = 0;
  for (uint32_t t = 0; t < frames; ++t) {
    Eigen::VectorXd q(nq), contact(feet);
    for (double& v : q) v = read<double>(f);
    for (double& v : contact) v = read<double>(f);
    const auto pose = robot.forward(q);
    std::vector<FootPoint> points;
    for (const auto& p : specs) points.push_back({robot.point_position(pose, p.link, p.local).z(),
        p.foot, robot.jacobian(pose, p.link, p.local).topRows(3)});
    const auto actual = no_slip(points, contact, options);
    if (actual.J.rows() != rows || actual.J.cols() != nv) throw std::runtime_error("NoSlip row shape");
    bool bad_frame = false;
    auto check = [&](double v, int field, std::size_t index) {
      const double expected = read<double>(f); ++values[field];
      if (std::memcmp(&v, &expected, 8)) {
        ++different[field]; bad_frame = true;
        maximum[field] = std::max(maximum[field], std::abs(v - expected));
        if (printed++ < 20) std::cerr << "frame=" << t << " field=" << fields[field]
            << " index=" << index << " got=" << std::hexfloat << v << " expected=" << expected << '\n';
      }
    };
    for (uint32_t i = 0; i < rows; ++i) for (uint32_t j = 0; j < nv; ++j) check(actual.J(i, j), 0, i * nv + j);
    for (uint32_t i = 0; i < rows; ++i) check(actual.desired[i], 1, i);
    for (uint32_t i = 0; i < rows; ++i) check(actual.weight[i], 2, i);
    different_frames += bad_frame;
  }
  if (f.peek() != EOF) throw std::runtime_error("extra NoSlip trajectory fixture data");
  for (int k = 0; k < 3; ++k) std::cout << fields[k] << " values=" << values[k]
      << " different=" << different[k] << " max_abs=" << maximum[k] << '\n';
  std::cout << "frames=" << frames << " different_frames=" << different_frames << '\n';
  return different_frames ? 1 : 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
