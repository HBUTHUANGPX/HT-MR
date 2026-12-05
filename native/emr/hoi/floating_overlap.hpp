#pragma once
#include "head_evaluator.hpp"
#include "body_stage.hpp"
namespace htmr::emr::hoi {
// Actual MuJoCo evaluation hand-hand pairs, zero-pose/tree exclusions and
// contype/conaffinity. Returns original deepest overlap in metres per frame.
Vector floating_hand_overlap(const NativeHeadEvaluator&,const CombinedHoiRobot&,
 const BodyStageBindings&,std::span<const std::string> hand_names,
 const std::array<Matrix,2>& floating_q,double distmax=.001);
}
