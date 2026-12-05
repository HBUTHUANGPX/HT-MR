#pragma once
#include "hand_model.hpp"
#include <array>
#include <filesystem>
namespace htmr::emr {
using HandPoints = std::vector<Eigen::Vector3d>;
struct HandMesh {
  HandPoints vertices;
  std::vector<Eigen::Vector3i> faces;
};
struct HandSamples {
  HandPoints points, normals;
  std::vector<int> component;
};
struct HandGeometryParameters {
  double pad_spacing = .0015, surface_spacing = .003, palmar_cos = .5;
  double apex_distal_fraction = 2. / 3, apex_plateau_tol = .001,
         belly_radius = .003;
  double centerline_band = .003, capsule_radius_percentile = 95.;
  int max_pad_samples = 2048, centerline_nodes = 17, seed = 0;
};
struct HandFingerSpec {
  std::array<std::string, 3> segments, flexion;
  std::string tip;
  std::vector<std::string> joints, abduction;
};
struct HandRobotSpec {
  std::string name, side, palm_link;
  std::filesystem::path urdf;
  double flexion_sign = 1;
  std::array<HandFingerSpec, 5> fingers;
  std::array<std::string, 4> palm_keypoints;
  std::vector<std::pair<std::string, std::string>> semantic;
  std::vector<std::pair<std::string, std::vector<std::string>>> components;
  std::vector<std::string> palm_group, capsule_segments, palm_test_segments,
      palm_test_exclude;
  int palm_hull_max_planes = 0;
  HandGeometryParameters parameters;
};
struct HandProductionGeometry {
  DexterousHandGeometry solver;
  std::vector<HandPoints> centerlines;
  std::vector<std::vector<bool>> palmar_masks, tactile_masks;
  HandPoints surface_normals, palm_hull_vertices;
  Eigen::Vector3d palm_normal;
  std::array<int, 18> region_pad;
  Eigen::Matrix3d rest_palm;
  std::array<double, 5> abduction_sign{};
  HandRobotSpec spec;
};
HandRobotSpec load_hand_robot_spec(const std::filesystem::path &json,
                                   const std::filesystem::path &assets);
// Same OBJ/STL loading and vertex merging as the production robot meshes.
HandMesh load_hand_mesh(const std::filesystem::path &);
std::vector<int> hand_voxel_indices(const HandPoints &, double spacing);
HandSamples hand_sample_surface(const HandMesh &, int count, int seed);
HandSamples hand_sample_union(const std::vector<HandMesh> &, double spacing,
                              int cap, int seed);
HandPoints hand_fit_centerline(const HandSamples &, const Eigen::Vector3d &axis,
                               const Eigen::Vector3d &palmar,
                               const Eigen::Vector3d &start,
                               const Eigen::Vector3d &end, double band,
                               int nodes);
std::pair<Eigen::Vector3d, Eigen::Vector3d>
hand_pad_apex(const HandSamples &, const std::vector<bool> &cone,
              const Eigen::Vector3d &axis, const Eigen::Vector3d &palmar,
              const HandGeometryParameters &);
std::vector<Eigen::Matrix3d> hand_shape_operators(const HandSamples &,
                                                  int neighbours = 10);
HandProductionGeometry derive_hand_production_geometry(const HandRobotSpec &);
} // namespace htmr::emr
