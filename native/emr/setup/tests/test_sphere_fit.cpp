#include "emr/geometry/sphere_fit.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::geometry;
void check(bool x, const char *s) {
  if (!x)
    throw std::runtime_error(s);
}
int main() {
  try {
    std::ifstream input(HTMR_SETUP_FIXTURES "/sphere-fit-reference.json");
    Json reference;
    input >> reference;
    Points shoulder(reference["parts"][0]["vertices"].size(), 3);
    for (int i = 0; i < shoulder.rows(); ++i)
      for (int k = 0; k < 3; ++k)
        shoulder(i, k) = reference["parts"][0]["vertices"][i][k];
    umr::Pcg64 random(0);
    auto sampled = hull_surface_samples(shoulder, 12, random);
    for (int i = 0; i < 12; ++i)
      for (int k = 0; k < 3; ++k)
        check(std::abs(sampled(i, k) -
                       reference["samples"][i][k].get<double>()) < 1e-15,
              "Python hull samples and Qhull facet ordering");
    auto refit = fit_link({HullPart{shoulder}},
                          FitSettings::from_json(reference["settings"]));
    check(refit.centers.rows() == 2, "Python shoulder sphere count");
    for (int i = 0; i < 2; ++i) {
      for (int k = 0; k < 3; ++k)
        check(std::abs(refit.centers(i, k) -
                       reference["expected_centers"][i][k].get<double>()) <
                  1e-14,
              "Python greedy shoulder center");
      check(std::abs(refit.radii[i] -
                     reference["expected_radii"][i].get<double>()) < 1e-14,
            "Python greedy shoulder radius");
    }
    for (auto &[key, value] : reference["expected_coverage"].items())
      check(std::abs(refit.report["coverage"][key].get<double>() -
                     value.get<double>()) < 1e-10,
            "Python independent coverage sample");
    auto edge_settings = FitSettings::from_json(reference["settings"]);
    edge_settings.target_frac = 0.8515000171661378;
    auto edge = fit_link({HullPart{shoulder}}, edge_settings);
    check(edge.radii.size() == 1,
          "NumPy float32 uncovered mean stopping boundary");
    auto d = fibonacci_directions(64);
    check((d.rowwise().norm().array() - 1).abs().maxCoeff() < 1e-14,
          "unit Fibonacci directions");
    Points box(8, 3);
    int i = 0;
    for (int x : {-1, 1})
      for (int y : {-1, 1})
        for (int z : {-1, 1})
          box.row(i++) << x * .1, y * .2, z * .3;
    auto [idx, rep] = support_points(box, 1e-7, 2000, 4000);
    check(idx.size() == 8, "box requires all corners");
    check(rep["max_error_mm"].get<double>() < 1e-10, "box support exact");
    auto fit = fit_link({SpherePart{Vec3(1, 2, 3), .05},
                         CapsulePart{Vec3::Zero(), Vec3(0, 0, .1), .02}});
    check(fit.radii.size() == 7, "primitive capsule sphere chain");
    check(fit.kinds.front() == "sphere", "sphere retained");
    check((fit.centers.row(0).transpose() - Vec3(1, 2, 3)).norm() == 0,
          "primitive center");
    auto s = fit_link({HullPart{box}});
    check(s.radii.size() > 0 && s.radii.size() <= 16, "greedy hull fit");
    check(s.report["inflation_bound_mm"].get<double>() <= 3.0000001,
          "inflation bound");
    auto s2 = fit_link({HullPart{box}});
    check(s.centers == s2.centers && s.radii == s2.radii, "fit deterministic");
    check(spheres_overlap(s.centers, s.radii, s.centers, s.radii) < 0,
          "self overlap");
    bool threw = false;
    try {
      fit_link({});
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    check(threw, "empty parts rejected");
    std::cout << "sphere_fit primitives, hull support, greedy coverage, "
                 "inflation and determinism passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
