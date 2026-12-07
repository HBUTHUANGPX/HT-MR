#pragma once
#include "emr/human/body.hpp"
#include "hand_sequence.hpp"
#include "production_geometry.hpp"
namespace htmr::emr {
// Raw surface in the same world frame and frame order as HumanMotion. No
// derived apex/normal/target table is needed. Optional normals/palmar labels
// are source inputs.
struct HumanHandSurface {
  std::vector<HandPoints> vertices, normals;
  std::vector<Eigen::Vector3i> faces;
  std::vector<int> regions;
  std::optional<std::vector<bool>> palmar;
  // Fixed model-reference pad apex (MANO reference_labels), distinct from TIP
  // keypoint bindings. When absent, derive from the first motion frame.
  std::optional<std::array<int, 5>> apex_vertices;
};
struct HumanHandKeypointMap {
  // Empty name uses keypoint_vertices[k] on the raw surface; never extrapolate
  // tips.
  std::array<std::string, 21> joints;
  std::array<int, 21> keypoint_vertices;
  HumanHandKeypointMap() { keypoint_vertices.fill(-1); }
};
struct NativeHumanHandInput {
  HumanMotion motion;
  HumanHandSurface surface;
  HumanHandKeypointMap mapping;
  std::vector<int> body_vertex_ids;
};
HumanHandKeypointMap
smplx_hand_keypoint_map(const std::string &side,
                        const std::array<int, 5> &tip_vertices);
struct PreparedHumanHandFrame {
  std::array<Eigen::Vector3d, 21> keypoints;
  Eigen::Matrix3d palm;
  std::array<Eigen::Vector3d, 20> bones;
  std::array<Eigen::Vector3d, 18> axes, palmar;
  std::array<Eigen::Vector3d, 5> apex, pad_normal;
};
struct PreparedHumanHand {
  std::string side;
  double fps;
  HumanHandSurface surface;
  std::vector<PreparedHumanHandFrame> frames;
};
PreparedHumanHand prepare_human_hand(const HumanMotion &, HumanHandSurface,
                                     const HumanHandKeypointMap &,
                                     const std::string &side);
struct HandRegionAnchor {
  Eigen::Vector3d point = Eigen::Vector3d::Zero(),
                  direction = Eigen::Vector3d::Zero();
  double force = 0;
  bool active = false;
};
using HandAnchors = std::vector<std::array<HandRegionAnchor, 18>>;
struct HandAnchorTrace {
  std::vector<std::array<Eigen::Vector3d,18>> centroid,smoothed,before_snap;
};
// App. A extraction returns raw patch weights, not newtons. Conversion to
// physical force is explicit; source force-balance/contact postprocessing are
// separate stages.
HandAnchors
extract_hand_anchors(const PreparedHumanHand &,
                     const Eigen::MatrixXd &vertex_weights,
                     int smooth_window = 11, double min_weight = 0,
                     const std::optional<Eigen::ArrayXX<bool>> &activity = {},
                     HandAnchorTrace* trace = nullptr);
struct HandThumbMap {
  Eigen::MatrixXd A;
  Eigen::VectorXd b;
  std::vector<std::string> joints;
  std::optional<Eigen::VectorXd> feature_min, feature_max;
};
HandThumbMap load_hand_thumb_map(const std::filesystem::path &);
enum class HandInitializerProfile { Float64, ProductionFloat32 };
struct HandPreparationOptions {
  HandPreparationOptions();
  HandInitializerProfile initializer_profile = HandInitializerProfile::Float64;
  bool literal_mcp = false, orientation_gate = false;
  double flexion_gain = 1, rho_gain = .5, orientation_low = .5,
         orientation_high = .8;
  std::array<double, 4> alpha{0, .15, .15, 0};
  int free_ramp = 10;
  double adapt_low = .5, adapt_high = 1, follow_cap = 0;
  DexterousHandSequenceOptions sequence;
};
struct HandPreparedClip {
  std::vector<DexterousHandFrameInput> inputs;
  std::vector<bool> thumb_in_domain;
};
HandPreparedClip
prepare_hand_clip(const HandProductionGeometry &, const DexterousHandModel &,
                  const PreparedHumanHand &, const HandAnchors &,
                  const HandThumbMap &, const HandPreparationOptions &,
                  const std::vector<DexterousHandFrame> &objects = {},
                  const Eigen::MatrixXd* initial_override = nullptr);
} // namespace htmr::emr
