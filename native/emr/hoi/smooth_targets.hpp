#pragma once
#include "emr/human/body.hpp"
#include <array>
namespace htmr::emr::hoi {
struct HoiSmoothTargets {
 std::vector<Eigen::Vector2d> hip_xy,knee_flex;
 std::vector<Eigen::Vector3d> head_still_human;
 std::vector<double> head_still_weight;
 std::vector<std::array<Eigen::Vector3d,2>> elbow_directions;
 std::vector<Eigen::Matrix3d> elbow_torso;
};
// Original leg_rows/head_still/elbow_rows preprocessing, preserving all frames.
// Knee limits are in LEFT, RIGHT order, excluding the floating base.
HoiSmoothTargets hoi_smooth_targets(const HumanMotion&,double scale,const Eigen::Matrix3d& torso_offset,
 const Eigen::Vector2d& knee_min,const Eigen::Vector2d& knee_max,
 double knee_sigma=2.,double still_mps=.05,double moving_mps=.10);
}
