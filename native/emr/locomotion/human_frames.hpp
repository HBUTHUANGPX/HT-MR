#pragma once
#include "prepared_frames.hpp"
#include "body.hpp"
#include "arms.hpp"
#include "scaling.hpp"
namespace htmr::emr {
struct ArmChainSpec {std::string shoulder,elbow,wrist;std::optional<Eigen::Vector3d> reference;};
struct HumanFrameOptions {
 std::optional<ClipParams> clip;
 PreparedOptions prepared;
 std::vector<std::string> pose_names,rotation_names,ankles,toes;
 std::vector<ArmChainSpec> arms;Eigen::Vector3d forward{0,0,1};double blend_degrees=20.;
 bool contact_enabled=false;double floor_percentile=5.,height_margin=.03,speed_threshold=.3;
};
std::vector<EngineFrame> frames_from_human(const HumanMotion&,const HumanFrameOptions&);
}
