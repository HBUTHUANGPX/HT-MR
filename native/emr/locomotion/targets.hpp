#pragma once
#include <Eigen/Core>
#include <vector>
namespace htmr::emr {
// Select the original call boundary, not an accuracy/tolerance level.
// Production init/scan uses RetargetCompiled; jit(vmap(preprocess)) uses the
// explicit frame/count layout supplied by frames_from_poses.
enum class TargetContext { RetargetCompiled, StandaloneVmapLinux };
enum class PositionMode { Upper, Leg, Root };
struct HumanPose { Eigen::Vector3d position; Eigen::Matrix3d rotation; };
struct TargetSpec { PositionMode mode; Eigen::Matrix3d rotation_offset; };
struct ScaleParams { double leg,upper,drop; };
std::vector<HumanPose> targets(const std::vector<HumanPose>&,const std::vector<TargetSpec>&,const std::vector<int>&hips,const Eigen::Vector3d&root_offset,const ScaleParams&, TargetContext = TargetContext::RetargetCompiled, int frame = 0, int frames = 1);
}
