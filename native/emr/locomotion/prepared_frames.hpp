#pragma once
#include "engine.hpp"
#include "contacts.hpp"
namespace htmr::emr {
struct PreparedOptions {
 std::vector<TargetSpec> targets;
 std::vector<int> hips;
 Eigen::Vector3d root_offset=Eigen::Vector3d::Zero();
 ScaleParams scale{1.,1.,0.};
 double fps=30.,sigma_position=0.,sigma_rotation=0.;
 std::vector<std::vector<int>> ankle_pose_indices;
 int min_frames=3,blend_frames=3,ramp_in_frames=0,target_lock_frames=0,target_lock_settle=3;
 bool no_slip=false,root_smoothing=false;int root=0;
 TargetContext target_context=TargetContext::RetargetCompiled;
};
// Input poses are the original pre-arm-adjusted [T, M*7] xyz/wxyz buffer.
// Arms/rest calibration and HumanMotion.poses belong to the caller.
std::vector<EngineFrame> frames_from_poses(const Eigen::MatrixXd&,const std::vector<std::vector<bool>>*contact,const PreparedOptions&);
}
