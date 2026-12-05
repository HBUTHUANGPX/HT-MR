#pragma once
#include "object_geometry.hpp"
#include "object_motion.hpp"
#include "object_feedback.hpp"
namespace htmr::emr::hoi {
struct HandTrajectoryInput {
  // Palm poses already solved by stage 2 and brought back to the human world.
  // No floating-hand solve or mirror conversion is fabricated by this stage.
  std::vector<Pose> world_palms;
  std::vector<Points> world_vertices;
  std::vector<unsigned char> contact;
};
struct ObjectTrajectoryOptions {
  double near_m=.05, far_m=.25;
  double near_position_sigma=3, near_rotation_sigma=6, free_sigma=6;
  int contact_ramp=10;
  double palm_free_scale=.1, lift_margin=5e-4, rest_speed=.01;
};
struct PalmTargets {
  std::vector<Pose> smoothed, near, free, target;
  Vector distance, contact_blend, blend, weight;
};
struct ObjectTrajectoryResult {
  Points delta;
  std::array<PalmTargets,2> hands; // RIGHT, LEFT, as original SIDES
  std::vector<Pose> stage1_object, object_poses;
  // part, frame. Original stage1_parts includes rest hold when no feedback E
  // was supplied (the original arrays alias in that branch).
  std::vector<std::vector<Pose>> stage1_parts, part_poses;
  std::optional<RestHold> hold;
  std::optional<ObjectFeedback> feedback;
};
// Native mesh preparation -> initial placement -> original stage-3 palm target
// subset -> original stage-4 shift feedback (from achieved body palms), or an
// explicit world transform -> rest hold. Body/hand solves remain upstream.
ObjectTrajectoryResult object_trajectory(const ObjectGeometry&, const SceneMap&,
    const std::array<HandTrajectoryInput,2>&, const ObjectTrajectoryOptions& = {},
    std::span<const Vec3> refined_delta = {}, std::span<const Pose> world_feedback = {},
    std::span<const Pose> original_human_object_poses = {},
    const ObjectFeedbackInput* computed_feedback = nullptr);
}
