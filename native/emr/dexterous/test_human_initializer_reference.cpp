#include "hand_mapping.hpp"
#include "human_preparation.hpp"
#include <array>
#include <bit>
#include <cassert>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    if (argc != 4)
      throw std::invalid_argument(
          "usage: test_human_initializer_reference fixtures robot.json assets");
    const bool exact = true;
    std::ifstream f(std::string(argv[1]) + "/human_preparation_67ad41c.txt");
    int T, N, F;
    f >> T >> N >> F;
    assert(T > 0 && N > 0 && F > 0);
    HumanHandSurface surface;
    surface.faces.resize(F);
    for (auto &tri : surface.faces)
      for (int k = 0; k < 3; ++k)
        f >> tri[k];
    surface.regions.resize(N);
    for (auto &r : surface.regions)
      f >> r;
    surface.palmar = std::vector<bool>(N);
    for (int v = 0; v < N; ++v) {
      int b;
      f >> b;
      (*surface.palmar)[v] = b;
    }
    HumanMotion motion;
    motion.human_model = "original-synthetic";
    motion.parents.resize(21, -1);
    HumanHandKeypointMap map;
    for (int k = 0; k < 21; ++k) {
      map.joints[k] = "kp" + std::to_string(k);
      motion.joint_names.push_back(map.joints[k]);
    }
    motion.positions.resize(T * 21);
    for (auto &p : motion.positions)
      for (int k = 0; k < 3; ++k)
        f >> p[k];
    motion.rest_positions.assign(motion.positions.begin(),
                                 motion.positions.begin() + 21);
    motion.rotations.assign(T * 21, Eigen::Matrix3d::Identity());
    surface.vertices.resize(T, HandPoints(N));
    for (auto &frame : surface.vertices)
      for (auto &p : frame)
        for (int k = 0; k < 3; ++k)
          f >> p[k];
    Eigen::MatrixXd weights(T, N);
    for (int t = 0; t < T; ++t)
      for (int v = 0; v < N; ++v)
        f >> weights(t, v);
    Eigen::ArrayXX<bool> activity(T, 18);
    for (int t = 0; t < T; ++t)
      for (int r = 0; r < 18; ++r) {
        int a;
        f >> a;
        activity(t, r) = a;
      }
    auto human = prepare_human_hand(motion, surface, map, "right");
    auto anchors = extract_hand_anchors(human, weights, 3, 0, activity);
    auto spec = load_hand_robot_spec(argv[2], argv[3]);
    auto g = derive_hand_production_geometry(spec);
    // Isolate the initializer consumer from production geometry arithmetic.
    // These are original-object inputs, never replacement expected outputs.
    std::ifstream geometry(std::string(argv[1]) +
                               "/initializer/original-geometry.bin",
                           std::ios::binary);
    auto original_value = [&]() {
      std::array<unsigned char, 8> b{};
      geometry.read(reinterpret_cast<char *>(b.data()), 8);
      if (!geometry)
        throw std::runtime_error("truncated original geometry");
      uint64_t bits = 0;
      for (int i = 0; i < 8; ++i)
        bits |= uint64_t(b[i]) << (8 * i);
      return std::bit_cast<double>(bits);
    };
    if (g.centerlines.size() != 17 || g.solver.tips.size() != 5)
      throw std::runtime_error("original geometry fixture shape");
    for (auto &line : g.centerlines) {
      if (line.size() != 17)
        throw std::runtime_error("centerline shape");
      for (auto &p : line)
        for (int k = 0; k < 3; ++k)
          p[k] = original_value();
    }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        g.rest_palm(i, j) = original_value();
    for (auto &tip : g.solver.tips)
      for (int k = 0; k < 3; ++k)
        tip.apex[k] = original_value();
    if (geometry.peek() != EOF)
      throw std::runtime_error("trailing original geometry bytes");
    DexterousHandModel robot(g.solver, spec.urdf.string());
    auto thumb =
        load_hand_thumb_map(std::string(argv[1]) + "/sharpa_thumb_map.json");
    HandPreparationOptions o;
    auto clip = prepare_hand_clip(g, robot, human, anchors, thumb, o);
    size_t mismatches = 0, values = 0;
    double maxerr = 0;
    std::string group;
    std::map<std::string, std::pair<size_t, double>> diff;
    auto value = [&](double got) {
      double ref;
      assert(bool(f >> ref));
      double err = std::abs(got - ref);
      bool bad =
          exact ? std::bit_cast<uint64_t>(got) != std::bit_cast<uint64_t>(ref)
                : err > 1e-10 + 1e-10 * std::abs(ref);
      mismatches += bad;
      ++values;
      maxerr = std::max(maxerr, err);
      diff[group].first += bad;
      diff[group].second = std::max(diff[group].second, err);
    };
    auto vec = [&](const Eigen::Vector3d &v) {
      for (int k = 0; k < 3; ++k)
        value(v[k]);
    };
    for (int t = 0; t < T; ++t) {
      auto &h = human.frames[t];
      group = "palm";
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
          value(h.palm(i, j));
      group = "bones";
      for (auto &v : h.bones)
        vec(v);
      group = "axes";
      for (auto &v : h.axes)
        vec(v);
      group = "palmar";
      for (auto &v : h.palmar)
        vec(v);
      group = "apex";
      for (auto &v : h.apex)
        vec(v);
      group = "normal";
      for (auto &v : h.pad_normal)
        vec(v);
      group = "anchor_c";
      for (auto &a : anchors[t])
        vec(a.point);
      group = "anchor_d";
      for (auto &a : anchors[t])
        vec(a.direction);
      group = "anchor_force";
      for (auto &a : anchors[t])
        value(a.force);
      group = "anchor_active";
      for (auto &a : anchors[t])
        value(a.active);
      group = "initializer";
      for (double v : clip.inputs[t].initial_q)
        value(v);
      group = "pad_targets";
      const auto &fr = clip.inputs[t].frame;
      for (size_t p = 0; p < fr.targets.pads.size(); ++p) {
        const auto &pad = fr.targets.pads[p];
        vec(pad.anchor);
        vec(pad.direction);
        value(pad.rho);
        value(pad.alpha);
        vec(fr.psi[p]);
        value(pad.active);
      }
      group = "style_targets";
      for (int v : fr.style_pads)
        value(v);
      for (auto &tip : fr.targets.tips)
        value(tip.weight);
      for (auto &bone : fr.targets.bones)
        value(bone.weight);
    }
    std::cout << std::setprecision(17);
    for (auto &[key, v] : diff)
      std::cout << key << " mismatches=" << v.first << " max_abs=" << v.second
                << '\n';
    std::cout << "human preparation original values=" << values
              << " mismatch=" << mismatches << " max_abs=" << maxerr << '\n';
    return mismatches ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
