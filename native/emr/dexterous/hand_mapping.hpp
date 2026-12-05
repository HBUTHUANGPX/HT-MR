#pragma once
#include "human_preparation.hpp"
#include "contact_sources.hpp"
namespace htmr::emr {
struct HandMotionResult {
  HandPreparedClip prepared;
  std::vector<DexterousHandFrameResult> frames;
  HandAnchors anchors;
};
// Complete raw solve from HumanMotion and its raw labelled surface/contact
// data. Robot geometry is derived here from URDF/meshes. No frozen
// geometry/target table, no Python, no geometry or solve callbacks. The contact
// weights are raw patch weights; physical force balancing and activity cleanup
// remain explicit inputs. Optional object frame data follows the existing
// convex-plane interface. Empty objects means no-object mode, not an implicitly
// generated pseudo-object. Post-solve filters/polish/bimanual scheduling are
// not part of this raw entry.
HandMotionResult map_hand_motion(
    const HandRobotSpec &, const HumanMotion &, HumanHandSurface,
    const HumanHandKeypointMap &, const Eigen::MatrixXd &contact_weights,
    const HandThumbMap &, const HandPreparationOptions &options = {},
    int anchor_window = 11,
    const std::optional<Eigen::ArrayXX<bool>> &cleaned_activity = {},
    const std::vector<DexterousHandFrame> &objects = {});
struct HandContactSourceInput {
  HandContactKind kind=HandContactKind::Video;
  Eigen::MatrixXd weights;
  std::vector<HandObjectBody> bodies;
  double threshold=.010;
  std::optional<uint64_t> ray_retry_seed;
  // Batch callers extract contacts on the full crop before a short solve.
  std::optional<HandAnchors> anchors;
};
// Source weights or actual moving triangle bodies -> cleanup -> physical forces
// -> targets -> native sequential solve. Object collision planes are a separate
// explicit boundary until raw part preparation is connected; a proximity body
// cannot silently enter as a collision-free object.
HandMotionResult map_hand_contact_motion(
    const HandRobotSpec&,const NativeHumanHandInput&,const HandContactSourceInput&,
    const HandThumbMap&,const HandPreparationOptions& = {},
    const HandContactPipeline& = {},const std::vector<DexterousHandFrame>& objects = {});
} // namespace htmr::emr
