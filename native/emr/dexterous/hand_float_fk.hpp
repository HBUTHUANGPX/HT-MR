#pragma once
#include "hand_model.hpp"
namespace htmr::emr {
// q is [frames, 6 + actuators]: world translation, axis-angle wrist, joints.
std::vector<std::vector<DexterousOtherCapsule>> hand_float_capsules(
    const DexterousHandModel&, const Eigen::MatrixXd& q, bool mirror=false,
    std::vector<std::vector<Eigen::Matrix4d>>* link_poses=nullptr);
// Optional poses are frame, geometry.link_names order, unmirrored float32 FK
// values promoted to double; used by the original HOI convex-link obstacles.
}
