#pragma once
#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <umr/random.hpp>
#include <variant>
#include <vector>
namespace htmr::emr::geometry {
using Vec3 = Eigen::Vector3d;
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
using Json = nlohmann::ordered_json;
struct SpherePart {
  Vec3 center;
  double radius;
};
struct CapsulePart {
  Vec3 p0, p1;
  double radius;
};
struct HullPart {
  Points vertices;
};
using Part = std::variant<SpherePart, CapsulePart, HullPart>;
struct FitSettings {
  double grid = .006, inflate = .003, tol = .002, target_frac = .99;
  int max_spheres = 16, n_targets = 6000;
  double min_radius = .004, capsule_spacing = .03;
  int n_check = 20000, seed = 0;
  Json to_json() const;
  static FitSettings from_json(const Json &);
};
struct LinkSpheres {
  Points centers;
  Eigen::VectorXd radii;
  std::vector<std::string> kinds;
  Json report;
};
struct Hull {
  std::vector<int> indices;
  std::vector<Eigen::Vector3i> faces;
  Points normals;
  Eigen::VectorXd offsets;
  double area = 0, volume = 0;
};
Hull convex_hull(const Points &);
Points fibonacci_directions(int n, double offset = .5);
std::pair<std::vector<int>, Json> support_points(const Points &,
                                                 double tol = .001,
                                                 int n_dirs = 50000,
                                                 int n_check = 400000);
Points part_vertices(const Part &, int directions = 2000);
Points hull_surface_samples(const Points &, int n, umr::Pcg64 &);
Points part_surface_samples(const Part &, int n, umr::Pcg64 &);
Points union_surface_samples(const std::vector<Part> &, int n, umr::Pcg64 &,
                             double eps = 1e-4, int min_per_part = 16);
double part_area(const Part &);
Eigen::VectorXd part_depth(const Points &, const Part &);
Eigen::VectorXd coverage_gap(const Points &, const Points &,
                             const Eigen::VectorXd &);
Json coverage_stats(const Eigen::VectorXd &);
LinkSpheres fit_link(const std::vector<Part> &,
                     const FitSettings &settings = FitSettings{});
double spheres_overlap(const Points &, const Eigen::VectorXd &, const Points &,
                       const Eigen::VectorXd &, double margin = 0);
} // namespace htmr::emr::geometry
