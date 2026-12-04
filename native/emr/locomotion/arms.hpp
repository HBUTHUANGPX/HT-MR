#pragma once
#include <Eigen/Core>
#include <vector>
#include <optional>
namespace htmr::emr {
struct ArmFrame { Eigen::Matrix3d shoulder_rotation,elbow_rotation; Eigen::Vector3d shoulder,elbow,wrist; };
std::vector<std::pair<Eigen::Matrix3d,Eigen::Matrix3d>> bone_arm_rotations(const std::vector<ArmFrame>&,const Eigen::Vector3d&forward={0,0,1},double blend_degrees=20,const std::optional<Eigen::Vector3d>&reference={});
}
