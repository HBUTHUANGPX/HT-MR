#pragma once
#include "human_preparation.hpp"
#include "emr/human/smplx.hpp"
namespace htmr::emr {
enum class SmplxHandReductionProfile { StandaloneLocal1, ProductionAmbient };
struct SmplxHandBodySurface {
  HumanMotion motion;
  std::vector<HandPoints> vertices;
  std::vector<Eigen::Vector3i> faces;
  std::vector<int> skinning_part;
};
// Full-pose float64 SMPL-X LBS: includes all 55 rotations, pose blend shapes,
// expression, the original hand mean and optional subject template.
SmplxHandBodySurface smplx_hand_body_surface(const SmplxParams&,
    const std::filesystem::path& model_root,int batch=128,
    SmplxHandReductionProfile profile=SmplxHandReductionProfile::StandaloneLocal1);
// Whole-body extraction extension: dominant skinning part and the source
// human.hand flat-pose palm/palmar labelling formulas. SMPL-X is not MANO.
NativeHumanHandInput smplx_hand_input(const SmplxParams&,
    const std::filesystem::path& model_root,const std::string& side,int batch=128,
    SmplxHandReductionProfile profile=SmplxHandReductionProfile::StandaloneLocal1);
}
