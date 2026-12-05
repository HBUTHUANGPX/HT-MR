#pragma once
#include "hand_grab.hpp"
#include "dataset_inputs.hpp"
#include "head_avoidance.hpp"
#include "pipeline_targets.hpp"
#include "pad_targets.hpp"
#include "head_evaluator.hpp"
namespace htmr::emr::hoi {
struct HoiPipelineResult {
 Matrix q;std::array<HandPipelineResult,2> hands;
 Matrix topology_body_q,topology_delta;
 HumanObjectTargets human_targets;
 ObjectTrajectoryResult object;
 umr::Value timing=umr::Value::object(),diagnostics=umr::Value::object(),meta=umr::Value::object();
};
// Immutable setup assets are built from native robot/model loaders. All human,
// hand and object sequence data enter through the raw native dataset adapter.
// BodyStage owns its original config binding; no prepared body trajectory is an
// input to this production cascade.
// surface_pad_cavity_depth_mm is the surface preset setting, independent of
// floating preset; default matches the pinned original surface default.
HoiPipelineResult retarget_hoi(const GrabHoiInput&,const CombinedHoiRobot&,BodyStage&,
 const HandRobotSpec&,const HandThumbMap&,const HandPipelineOptions&,
 const StandardHead&,const HeadAvoidance&,const umr::Value& full_config, const NativeHeadEvaluator& evaluator, double surface_pad_cavity_depth_mm=0);
HoiPipelineResult retarget_hoi(const NativeHoiInput&,const CombinedHoiRobot&,BodyStage&,
 const HandRobotSpec&,const HandThumbMap&,const HandPipelineOptions&,
 const StandardHead&,const HeadAvoidance&,const umr::Value& full_config, const NativeHeadEvaluator& evaluator, double surface_pad_cavity_depth_mm=0);
}
