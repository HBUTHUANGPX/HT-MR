// Link against htmr-emr-evaluation. Optional argv[1] is the original-generated
// oracle from generate_hoi_geometry_oracle.cpp. No large fixture/binary in git.
#include "hoi_geometry.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <unistd.h>
using namespace htmr::emr;
using namespace htmr::emr::eval::hoi_eval;
using htmr::emr::eval::Matrix;
namespace {
void check(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
Matrix matrix(const Json &j) {
  Matrix out(j.size(), 3);
  for (size_t i = 0; i < j.size(); ++i)
    for (int k = 0; k < 3; ++k)
      out(i, k) = j[i][k].get<double>();
  return out;
}
HandPoints points(const Json &j) {
  HandPoints out;
  for (auto &v : j)
    out.emplace_back(v[0].get<double>(), v[1].get<double>(),
                     v[2].get<double>());
  return out;
}
void close(double a, double b, double tolerance, const std::string &why) {
  check(std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance,
        why + ": " + std::to_string(a) + " vs " + std::to_string(b));
}
} // namespace
int main(int argc, char **argv) try {
  // Float32 interpolation, clamping, and Euclidean distance outside the grid.
  ObjectSDF grid;
  grid.shape = {2, 2, 2};
  grid.pitch = .5;
  grid.grid = {0, 1, 2, 3, 4, 5, 6, 7};
  Matrix q(4, 3);
  q << .25, .25, .25, .5, .5, .5, 1., .5, .5, -.5, -.5, -.5;
  auto values = grid(q);
  close(values[0], 3.5, 0, "trilinear center");
  close(values[1], 7, 0, "upper boundary");
  close(values[2], 7.5, 0, "outside upper");
  close(values[3], std::sqrt(.75), 1e-15, "outside corner");
  Matrix b(3, 3);
  b << 0, 0, 0, 1, 0, 0, 2, 2, 0;
  auto bs = box_sdf(Eigen::Vector3d::Ones(), b);
  close(bs[0], -1, 0, "box inside");
  close(bs[1], 0, 0, "box surface");
  close(bs[2], std::sqrt(2.), 1e-15, "box outside");
  // Reference cKDTree accepts squared distances strictly below band^2 even
  // when sqrt rounds to the band. Dropping those nodes changes the far EDT.
  // Keep this regression runnable without the external full-grid oracle.
  HandMesh band_box;
  for (double x : {-.0055, .0055})
    for (double y : {-.0065, .0065})
      for (double z : {-.0085, .0085})
        band_box.vertices.emplace_back(x, y, z);
  band_box.faces = {{1, 3, 0}, {4, 1, 0}, {0, 3, 2}, {2, 4, 0},
                    {1, 7, 3}, {5, 1, 4}, {5, 7, 1}, {3, 7, 2},
                    {6, 4, 2}, {2, 7, 6}, {6, 5, 4}, {7, 5, 6}};
  auto band_grid = ObjectSDF::build(band_box, false);
  check(band_grid.shape == Eigen::Vector3i(49, 50, 53),
        "band regression shape");
  close(band_grid.grid.at(10619), 0.038616843521595, 1e-8,
        "band boundary EDT regression");
  if (argc > 1) {
    std::ifstream in(argv[1]);
    check(bool(in), "oracle file missing");
    Json oracle;
    in >> oracle;
    check(oracle.at("schema") == 1, "oracle schema");
    for (auto &c : oracle.at("hulls")) {
      std::vector<htmr::emr::eval::SolePoint> p;
      auto pts = points(c.at("points"));
      for (size_t i = 0; i < pts.size(); ++i)
        p.push_back({pts[i], c.at("radii")[i].get<double>(), -1});
      Matrix actual =
                 hull_samples(p, c.at("spacing"), c.at("cap"), c.at("seed")),
             expected = matrix(c.at("expected"));
      check(actual.rows() == expected.rows(),
            "hull sample count: " + c.at("name").get<std::string>());
      check((actual - expected).cwiseAbs().maxCoeff() < 1e-11,
            "hull sample coordinates/order: " +
                c.at("name").get<std::string>());
    }
    auto dir = std::filesystem::temp_directory_path() /
               ("htmr-hoi-sdf-test-" + std::to_string(getpid()));
    struct Cleanup {
      std::filesystem::path p;
      ~Cleanup() {
        std::error_code e;
        std::filesystem::remove_all(p, e);
      }
    } cleanup{dir};
    for (auto &c : oracle.at("sdfs")) {
      HandMesh mesh;
      mesh.vertices = points(c.at("vertices"));
      for (auto &f : c.at("faces"))
        mesh.faces.emplace_back(f[0].get<int>(), f[1].get<int>(),
                                f[2].get<int>());
      std::optional<HandPoints> pocket;
      if (!c.at("pocket").is_null())
        pocket = points(c.at("pocket"));
      auto build = [&]() {
        return ObjectSDF::build(mesh, c.at("cavity"), c.at("name"), dir, pocket,
                                c.at("seed"), c.at("radius"));
      };
      auto actual = build(), cached = build();
      check(actual.grid == cached.grid && actual.info == cached.info,
            "cache round trip");
      for (int k = 0; k < 3; ++k) {
        check(actual.shape[k] == c.at("shape")[k].get<int>(), "grid extent");
        close(actual.origin[k], c.at("origin")[k], 1e-15, "grid origin");
      }
      check(actual.grid.size() == c.at("grid").size(), "grid count");
      for (size_t i = 0; i < actual.grid.size(); ++i)
        close(actual.grid[i], c.at("grid")[i], 1e-7,
              c.at("name").get<std::string>() + " grid node " +
                  std::to_string(i));
      check(actual.info == c.at("info"), "hand-free pocket report");
      auto sampled = actual(matrix(c.at("queries")));
      for (Eigen::Index i = 0; i < sampled.size(); ++i)
        close(sampled[i], c.at("expected")[i], 1e-7, "SDF query");
    }
  }
  std::cout << "HOI geometry checks passed"
            << (argc > 1 ? " (original hulls and full SDF grids)"
                         : " (analytic kernels)")
            << '\n';
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
