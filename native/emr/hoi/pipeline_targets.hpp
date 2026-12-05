#pragma once
#include "body_stage.hpp"
#include "human_object.hpp"
#include "smooth_targets.hpp"
namespace htmr::emr::hoi {
struct HoiBodyTargets {
 BodyStageRawInput raw;
 std::vector<int> finger_columns;
 std::vector<Eigen::Vector2d> palm_weights,blend,contact_blend;
 std::array<std::vector<Pose>,2> near_palms,smoothed_palms;
};
// Raw full-clip human motion and internally solved floating hands -> all
// posture/palm/finger channels. Pads/head constraints are attached by the
// cascade before BodyStage::frames; no solved body intermediates are accepted.
HoiBodyTargets make_hoi_body_targets(const HumanMotion&,const HumanObjectTargets&,
 const std::array<Matrix,2>& floating,const CombinedHoiRobot&,
 std::span<const std::string> hand_joint_names,std::span<const std::string> body_joint_names,
 const Vector& joint_min,const Vector& joint_max,const Mat3& torso_offset,
 const umr::Value& config,const Vector& object_lift,bool articulated=false);
}
