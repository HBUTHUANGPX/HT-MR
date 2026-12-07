#pragma once
#include "emr/human/body.hpp"
#include "head_fit.hpp"
#include "object_motion.hpp"
#include "raw_mesh.hpp"
#include "umr/value.hpp"
#include <functional>
struct mjModel_;
namespace htmr::emr::hoi {
struct HeadAvoidanceOptions {
  bool head_relation = true, object_topology = true, topo_head = true;
  double head_near_m = .20, head_far_m = .30, head_sigma_frames = 2, head_clearance_m = .003;
  double head_max_offset_m = .08, head_max_push_m = .12, head_fit_median_m = .03;
  int head_rounds = 2;
  double head_repush_resolve_mm = 10, head_pin_sigma_frames = 4;
  int head_hull_points = 200, head_robot_hull_points = 200, head_slabs = 6;
  int topo_object_points = 40;
  double topo_decay_k = 5, topo_reg = .005, topo_sigma_frames = 3, topo_max_m = .25;
  double topo_lift_low = .01, topo_lift_high = .04;
  bool anchor_eyes = true;
  double head_turn = 1, head_offset_sigma_frames = 6, head_clear_sigma_frames = 6;
};
HeadAvoidanceOptions head_avoidance_options(const umr::Value &);
struct HeadHull {
  Points points;
  Matrix planes;
};
struct RobotHeadGeometry {
  std::string link, mesh;
  Vec3 center = Vec3::Zero(), eye = Vec3::Zero();
  Landmarks fit;
  HeadHull hull;
  std::vector<HeadHull> pieces;
  std::vector<std::string> fixed_joints;
};
// Mesh vertices/faces are the evaluator's actual mesh in the torso frame;
// center is its actual geom origin, not a vertex-average surrogate.
RobotHeadGeometry prepare_robot_head(const RawMesh &torso_mesh, const Vec3 &geom_origin,
                                     const StandardHead &, const Landmarks &labels = {},
                                     const HeadAvoidanceOptions &options = {});
// Use the evaluator's compiled model and its eval_geoms+visual_geoms order.
// This preserves MuJoCo mesh recentering/float32 storage and zero-pose ancestry.
std::optional<RobotHeadGeometry>
robot_head_from_mujoco(const mjModel_ &, const std::string &torso, const std::string &mesh,
                       std::span<const int> ordered_geoms, const StandardHead &,
                       const Landmarks &labels = {}, const HeadAvoidanceOptions &options = {});
// NumPy batched matmul arithmetic for E @ P_all and rotated object poses.
std::vector<Pose> head_transform_poses(std::span<const Pose> world, std::span<const Pose> local);
HeadHull head_convex_hull(std::span<const Vec3>);
struct HeadObjectGeometry {
  // One entry per ObjectClip part; actual convex decomposition vertices.
  // Empty decomposition or open cavity uses that part's original vertices.
  std::vector<std::vector<Points>> decomposition;
  bool open_cavity = false;
};
struct HeadHumanFrames {
  Points head, eyes;
  std::vector<Mat3> head_rotation;
  // Original TOPO_LINKS body points excluding head; optional fitted HEAD_POINTS
  // are appended by the caller using human_head_points (never robot proxies).
  std::vector<Points> topology;
};
// Extract original TOPO_LINKS order and actual SMPL-X fitted human points.
HeadHumanFrames head_human_frames(const htmr::emr::HumanMotion &, const StandardHead &,
                                  bool fitted = true);
struct HeadRobotFrames {
  std::vector<Pose> torso;
  // Same TOPO_LINKS order excluding head; fitted head points appended internally.
  std::vector<Points> topology;
};
// q is Frax [world xyz,wxyz,independent joints]. Calls production FK once/frame.
HeadRobotFrames head_robot_frames(const RobotKinematics &, const Eigen::MatrixXd &q,
                                  const std::string &torso);
struct HeadOffsetResult {
  std::optional<Points> offset;
  bool skipped = false;
  int phase_frames = 0;
  std::map<std::string, double> diagnostics;
  std::optional<Vec3> median_xyz_held_mm;
};
struct HeadTurnResult {
  std::vector<Pose> transforms;
  std::vector<Mat3> rotations;
  double median_degrees = 0, max_degrees = 0;
};
struct HeadRepushDecision {
  Points extra;
  double max_mm = 0;
  bool apply = false, resolve = false;
};
struct HeadPin {
  std::vector<Pose> torso;
  Points centers;
  Vector weights;
};
// Parent owns body solving and palm target arrays. These callbacks expose each
// original mutation in order, including a sub-resolve-threshold repush.
struct HeadRelationCallbacks {
  std::function<void(const Points &, const std::optional<HeadPin> &)> update_targets;
  std::function<HeadRobotFrames(const Points &, bool)> solve;
};
struct HeadRelationResult {
  Points delta;
  HeadRobotFrames robot;
  HeadOffsetResult initial;
  std::vector<HeadRepushDecision> repushes;
};
struct HeadTopologyCallbacks {
  // Solve with palm_w AND pad_w zero, second=false; update trunk smoothing
  // targets from that solution if enabled, and return its actual FK.
  std::function<HeadRobotFrames()> solve_body_only;
  // Nonempty world_turn: apply E @ P_all, then rebuild palm positions/rotations.
  // Empty world_turn: translations only. Invoked after each accepted placement.
  std::function<void(const Points &, std::span<const Pose> world_turn)> retarget_palms;
};
struct HeadTopologyResult {
  ObjectClip clip;
  Points delta;
  std::optional<HeadRobotFrames> body_only;
  std::optional<HeadTurnResult> accepted_turn;
  bool turn_attempted = false;
  HeadOffsetResult turn_fit, topology;
};
class HeadAvoidance {
public:
  HeadAvoidance(std::optional<RobotHeadGeometry>, HeadAvoidanceOptions = {});
  HeadTopologyResult apply_topology_and_head_turn(const ObjectClip &, const HeadObjectGeometry &,
                                                  const SceneMap &, const HeadHumanFrames &,
                                                  const Mat3 &torso_rotation_offset,
                                                  std::span<const Vec3> delta, const Vector &held,
                                                  bool articulated,
                                                  const HeadTopologyCallbacks &) const;
  HeadRelationResult apply_head_relation(const ObjectClip &, const HeadObjectGeometry &,
                                         const SceneMap &, const HeadHumanFrames &,
                                         const HeadRobotFrames &, const Mat3 &,
                                         std::span<const Vec3> delta, const Vector &phase_weights,
                                         const HeadRelationCallbacks &,
                                         std::span<const Mat3> turned = {}) const;
  const std::optional<RobotHeadGeometry> &geometry() const { return head_; }
  Vector phase_weights(const ObjectClip &, const HeadHumanFrames &) const;
  Vector lift_weight(const ObjectClip &) const;
  Points head_centers(const HeadRobotFrames &) const;
  HeadTurnResult head_turn(const HeadHumanFrames &, const HeadRobotFrames &,
                           const Mat3 &torso_rotation_offset, const Vector &) const;
  Vector head_push(const ObjectClip &, const HeadObjectGeometry &, const HeadRobotFrames &,
                   std::span<const Vec3> delta, std::span<const unsigned char> frames) const;
  Points head_clear(const ObjectClip &, const HeadObjectGeometry &, const HeadRobotFrames &,
                    std::span<const Vec3> delta, std::span<const unsigned char> frames) const;
  HeadOffsetResult head_offset(const ObjectClip &, const HeadObjectGeometry &, const SceneMap &,
                               const HeadHumanFrames &, const HeadRobotFrames &,
                               const Mat3 &torso_rotation_offset, std::span<const Vec3> delta,
                               bool capped = true, std::span<const Mat3> turned = {}) const;
  HeadRepushDecision head_repush(const ObjectClip &, const HeadObjectGeometry &,
                                 const HeadRobotFrames &, std::span<const Vec3> delta,
                                 std::span<const unsigned char> frames) const;
  HeadPin head_pin(const HeadRobotFrames &, const Vector &) const;
  HeadOffsetResult topology_offset(const ObjectClip &, const SceneMap &, const HeadHumanFrames &,
                                   const HeadRobotFrames &, std::span<const Vec3> delta,
                                   const Vector &held) const;

private:
  std::optional<RobotHeadGeometry> head_;
  HeadAvoidanceOptions options_;
};
Matrix head_laplacian_topology(std::span<const Vec3>, double decay_k, double eps = 1e-6);
} // namespace htmr::emr::hoi
