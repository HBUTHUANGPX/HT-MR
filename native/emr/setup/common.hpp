#pragma once
#include "../config/registry.hpp"
#include "../eval/robot_model.hpp"
#include "../geometry/sphere_fit.hpp"
#include <map>
#include <mujoco/mujoco.h>
namespace htmr::emr::setup {
using namespace geometry;
using Path = std::filesystem::path;
EmrRoots setup_roots();
Json read_json(const Path &);
Json read_yaml(const Path &);
void write_yaml(const Path &, const Json &, const std::string &generator);
void write_config(const Path &, const Json &);
std::string sha256(const Path &);
Json git_commit(const Path &);
double rounded(double, int digits = 4);
Json vector_json(const Vec3 &, int digits = 6);
Json points_json(const Points &, int digits = 6);
struct Context {
  EmrRoots roots;
  Path config_path;
  Json raw, config;
  std::string name, geometry, foot_geometry;
  std::vector<std::string> links;
  std::array<std::string, 2> feet;
  std::unique_ptr<eval::RobotModel> robot;
  Context(const std::string &, const std::string &geometry_override = "");
  Path model_path() const;
  int body(const std::string &) const;
  int tree_distance(int, int) const;
  void zero();
  std::map<std::string, std::vector<Part>>
  parts(const std::vector<int> &geoms = {},
        const std::vector<std::string> &selected_links = {}) const;
  std::vector<int> sole_geoms(int side) const;
  std::vector<std::pair<std::string, std::string>> default_pairs() const;
};
using SphereMap = std::map<std::string, LinkSpheres>;
std::pair<Json, Json> self_collision_pairs(Context &, const SphereMap &,
                                           int tree_distance);
Json rounded_report(const Json &);
int spheres_main(int, char **);
int floor_main(int, char **);
int capsules_main(int, char **);
int build_hoi_main(int, char **);
int collision_setup_main(int, char **);
int fetch_assets_main(int, char **);
int derive_dex5_main(int, char **);
int fit_thumb_map_main(int, char **);
int setup_main(int, char **);
} // namespace htmr::emr::setup
