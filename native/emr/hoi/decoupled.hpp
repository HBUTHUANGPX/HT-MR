#pragma once
#include "dataset_inputs.hpp"
#include "hand_grab.hpp"
#include "hoi_result.hpp"
#include "robot_composition.hpp"
#include "emr/locomotion/runner.hpp"

namespace htmr::emr::hoi {
// Independent locomotion and floating-hand solves; only finger angles are
// copied into the combined robot. Input and output poses remain in metres.
class DecoupledMethod {
public:
 DecoupledMethod(RunnerOptions,CombinedHoiRobot,const umr::Value& overrides=umr::Value::object(),
                 std::filesystem::path thumb={},std::filesystem::path evaluator={});
 HoiResult retarget(const GrabHoiInput&,const std::string& clip) const;
 HoiResult retarget(const NativeHoiInput&) const;
private:
 HoiResult solve(const HumanMotion&,const MeshClip&,std::array<HandPairInput,2>,
                 const std::vector<int64_t>&,const std::string& dataset,
                 const std::string& clip,const std::string& object_name,
                 const std::vector<std::string>& parts) const;
 RunnerOptions options_;
 CombinedHoiRobot combined_;
 umr::Value config_;
 std::filesystem::path thumb_,evaluator_;
};
}
