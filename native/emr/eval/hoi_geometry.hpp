#pragma once
#include "emr/dexterous/hand_metrics.hpp"
#include "emr/hoi/robot_composition.hpp"
#include "robot_model.hpp"
#include <nlohmann/json.hpp>
#include <optional>
#include <set>

namespace htmr::emr::eval::hoi_eval {
using Json = nlohmann::ordered_json;
using Pose = Eigen::Matrix4d;
// Side-indexed arrays are right, left. Link/foot arrays are left, right.
struct ObjectSDF {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double pitch = .0015;
  Eigen::Vector3i shape = Eigen::Vector3i::Zero();
  std::vector<float> grid; // C order [x,y,z]
  Json info = Json::object();
  Eigen::VectorXd operator()(const Matrix &local) const;
  static ObjectSDF build(const HandMesh &, bool cavity,
                         const std::string &label = "object",
                         const std::filesystem::path &cache_root = {},
                         const std::optional<HandPoints> &pocket_points = {},
                         double pocket_seed_m = .006,
                         double pocket_radius_m = .010);
};
// Original cavity_fill occupancy/depth and voxel counts. The shared hand-free
// carving primitive can mutate the returned solid for per-hand scoring.
HandCavitySolid build_hoi_scoring_solid(const HandMesh &, double pitch = .001);
Eigen::VectorXd box_sdf(const Eigen::Vector3d &half, const Matrix &local);
Matrix hull_samples(const std::vector<SolePoint> &, double spacing, int cap,
                    int seed = 0);
struct RobotContext {
  std::string name;
  std::shared_ptr<RobotModel> mj;
  hoi::CombinedHoiRobot composition; // naming, joint maps, mounts and mirror
  HandRobotSpec hand_cfg;
  HandMetricsModel hand_robot;
  Matrix samples_local;
  Eigen::VectorXi samples_geom, sample_kind;
  std::array<std::set<int>, 2> hand_bodies;
  int head_geom = -1;
  std::array<int, 2> palm_body{{-1, -1}};
  Eigen::VectorXi sample_parts, mano_parts;
  Json extra = Json::object();
};
RobotContext build_context(const std::filesystem::path &config_root,
                           const std::filesystem::path &assets_root,
                           const std::string &robot = "unitree_g1_sharpa_wave",
                           std::shared_ptr<RobotModel> model = {});
struct FrameGeometry {
  std::array<Matrix, 2> hand_min, hand_min_filled; // each T x parts
  Matrix hand_tab, foot_low;                       // T x 2
  Eigen::VectorXd body_obj, body_tab, head_pen, head_min, floor;
  std::map<std::string, Eigen::VectorXd> pen_cls;
  std::map<std::string, int> self_pairs;
  std::map<std::string, std::array<Matrix, 2>> links; // each T x 3
  std::vector<Eigen::Matrix3d> torso_R, pelvis_R;
  Matrix head;
  std::array<std::vector<Pose>, 2> palm;
};
// Object poses are [frame][part]. Empty hand_sdfs[side] reuses filled sdfs.
FrameGeometry
eval_mj_frames(const Matrix &q,
               const std::vector<std::vector<Pose>> &object_poses,
               double object_scale, const std::vector<ObjectSDF> &sdfs,
               const std::array<std::vector<ObjectSDF>, 2> &hand_sdfs,
               const std::optional<std::vector<Pose>> &table,
               const Eigen::Vector3d &table_center,
               const Eigen::Vector3d &table_half, RobotContext &context);
} // namespace htmr::emr::eval::hoi_eval
