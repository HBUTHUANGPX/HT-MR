#include "production_geometry.hpp"
#include <bit>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    auto s = load_hand_robot_spec(argv[1], argv[2]);
    auto native = derive_hand_production_geometry(s);
    std::ifstream f(argv[3]);
    auto reference = DexterousHandModel::load(f, s.urdf.string());
    const auto &a = native.solver;
    const auto &b = reference.geometry();
    bool exact = argc > 4;
    size_t count = 0, bad = 0;
    std::string group;
    std::map<std::string, std::pair<size_t, double>> groups;
    auto equal = [](bool v) {
      if (!v)
        throw std::runtime_error("geometry topology/order mismatch");
    };
    equal(a.link_names == b.link_names && a.joint_names == b.joint_names &&
          a.pads.size() == b.pads.size() &&
          a.surface.size() == b.surface.size() &&
          a.capsules.size() == b.capsules.size() &&
          a.palm_planes.size() == b.palm_planes.size() &&
          a.palm_tests.size() == b.palm_tests.size());
    auto check = [&](double x, double y) {
      double e = std::abs(x - y);
      bool fail = exact
                      ? std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y)
                      : e > 1e-9 + 1e-10 * std::abs(y);
      ++count;
      bad += fail;
      groups[group].first += fail;
      groups[group].second = std::max(groups[group].second, e);
    };
    auto v = [&](const Eigen::Vector3d &x, const Eigen::Vector3d &y) {
      for (int k = 0; k < 3; ++k)
        check(x[k], y[k]);
    };
    for (size_t i = 0; i < a.pads.size(); ++i) {
      auto &x = a.pads[i];
      auto &y = b.pads[i];
      equal(x.link == y.link && x.samples.size() == y.samples.size());
      group = "pad_frames";
      v(x.axis, y.axis);
      v(x.palmar, y.palmar);
      for (size_t j = 0; j < x.samples.size(); ++j) {
        auto &p = x.samples[j];
        auto &q = y.samples[j];
        equal(p.valid == q.valid && p.solver_valid == q.solver_valid);
        group = "pad_samples";
        v(p.point, q.point);
        group = "pad_normals";
        v(p.normal, q.normal);
        group = "pad_shape";
        for (int u = 0; u < 3; ++u)
          for (int w = 0; w < 3; ++w)
            check(p.shape(u, w), q.shape(u, w));
      }
    }
    group = "tips";
    for (size_t i = 0; i < a.tips.size(); ++i) {
      equal(a.tips[i].link == b.tips[i].link);
      v(a.tips[i].apex, b.tips[i].apex);
      v(a.tips[i].belly, b.tips[i].belly);
    }
    group = "capsules";
    for (size_t i = 0; i < a.capsules.size(); ++i) {
      equal(a.capsules[i].link == b.capsules[i].link);
      v(a.capsules[i].p0, b.capsules[i].p0);
      v(a.capsules[i].p1, b.capsules[i].p1);
      check(a.capsules[i].radius, b.capsules[i].radius);
    }
    equal(a.self_pairs == b.self_pairs);
    group = "surfaces";
    for (size_t i = 0; i < a.surface.size(); ++i) {
      equal(a.surface[i].link == b.surface[i].link);
      v(a.surface[i].point, b.surface[i].point);
    }
    group = "palm_planes";
    for (size_t i = 0; i < a.palm_planes.size(); ++i) {
      v(a.palm_planes[i].normal, b.palm_planes[i].normal);
      check(a.palm_planes[i].offset, b.palm_planes[i].offset);
    }
    group = "palm_coarse";
    equal(a.palm_coarse_planes.size() == b.palm_coarse_planes.size());
    for (size_t i = 0; i < a.palm_coarse_planes.size(); ++i) {
      v(a.palm_coarse_planes[i].normal, b.palm_coarse_planes[i].normal);
      check(a.palm_coarse_planes[i].offset, b.palm_coarse_planes[i].offset);
    }
    group = "palm_tests";
    for (size_t i = 0; i < a.palm_tests.size(); ++i) {
      auto &x = a.palm_tests[i];
      auto &y = b.palm_tests[i];
      equal(x.link == y.link && x.axis.size() == y.axis.size() &&
            x.points.size() == y.points.size());
      check(x.cover_radius, y.cover_radius);
      for (size_t j = 0; j < x.axis.size(); ++j)
        v(x.axis[j], y.axis[j]);
      for (size_t j = 0; j < x.points.size(); ++j)
        v(x.points[j], y.points[j]);
    }
    std::ifstream extra(
        std::filesystem::path(argv[3]).parent_path().parent_path() /
        "production_extra_67ad41c.txt");
    auto extra_values = [&](const std::string &name,
                            const std::vector<double> &values) {
      group = name;
      size_t n;
      equal(bool(extra >> n) && n == values.size());
      for (double x : values) {
        double y;
        equal(bool(extra >> y));
        check(x, y);
      }
    };
    std::vector<double> flat;
    for (auto &line : native.centerlines)
      for (auto &point : line)
        for (int k = 0; k < 3; ++k)
          flat.push_back(point[k]);
    extra_values("centerlines", flat);
    flat.clear();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        flat.push_back(native.rest_palm(i, j));
    extra_values("rest_palm", flat);
    extra_values("abduction_sign",
                 std::vector<double>(native.abduction_sign.begin(),
                                     native.abduction_sign.end()));
    flat.clear();
    for (auto &mask : native.palmar_masks)
      for (bool b : mask)
        flat.push_back(b);
    extra_values("palmar_masks", flat);
    flat.clear();
    for (auto &mask : native.tactile_masks)
      for (bool b : mask)
        flat.push_back(b);
    extra_values("tactile_masks", flat);
    flat.clear();
    for (auto &point : native.surface_normals)
      for (int k = 0; k < 3; ++k)
        flat.push_back(point[k]);
    extra_values("surface_normals", flat);
    extra_values("palm_normal", {native.palm_normal[0], native.palm_normal[1],
                                 native.palm_normal[2]});
    std::cout << std::setprecision(17);
    for (auto &[k, v] : groups)
      std::cout << k << " mismatch=" << v.first << " max_abs=" << v.second
                << '\n';
    std::cout << "production geometry values=" << count << " mismatch=" << bad
              << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
