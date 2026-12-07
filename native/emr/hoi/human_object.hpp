#pragma once
#include "object_trajectory.hpp"
#include "head_asset.hpp"
#include "emr/human/motion.hpp"
namespace htmr::emr::hoi {
struct HumanObjectRobot {
  double leg_length=0, ankle_height=0;
  std::vector<std::string> human_ankles{"left_ankle","right_ankle"};
  // Required left-hand local reflection from the real robot HOI config.
  Mat3 left_hand_mirror=Mat3::Constant(std::numeric_limits<double>::quiet_NaN());
};
struct HumanObjectHand {
  Matrix floating_q; // original stage-2 [T,6+n], translation/rotvec/fingers
  std::vector<Points> world_vertices; // original MANO surface, never joint proxies
  std::vector<unsigned char> contact;
};
struct HumanObjectTargets {
  double human_leg=0, ankle_height=0;
  SceneMap scene;
  std::array<std::vector<Pose>,2> world_palms;
  ObjectTrajectoryResult object;
  std::vector<std::array<std::array<Vec3,2>,2>> arm_directions; // T,left/right,upper/lower
  std::vector<Points> head_points;
};
HumanObjectTargets human_object_targets(const HumanMotion&,const ObjectGeometry&,
    const std::array<HumanObjectHand,2>&,const HumanObjectRobot&,const StandardHead&,
    std::span<const std::string> head_names,const ObjectTrajectoryOptions& = {},
    std::span<const Vec3> refined_delta={},std::span<const Pose> feedback={},
    const ObjectFeedbackInput* computed_feedback=nullptr);
// Production dispatcher reads raw SMPLX motion parameters and runs native FK.
// It does not require prepared joint/target tables or a Python preprocessing step.
HumanObjectTargets human_object_from_npz(const std::filesystem::path& motion,
    const std::filesystem::path& model_root,const ObjectGeometry&,
    const std::array<HumanObjectHand,2>&,const HumanObjectRobot&,
    std::span<const std::string> head_names,const ObjectTrajectoryOptions& = {},
    std::span<const Vec3> refined_delta={},std::span<const Pose> feedback={},
    const ObjectFeedbackInput* computed_feedback=nullptr);
}
