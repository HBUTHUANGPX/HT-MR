#pragma once

#include <cstddef>

namespace htmr::spark {

// Generalized coordinate & tangent dimensions for SE(3) floating-base humanoids:
// - Pinocchio configuration q = [p_x, p_y, p_z, q_x, q_y, q_z, q_w, q_j...]
// - HT-MR configuration     q = [p_x, p_y, p_z, q_w, q_x, q_y, q_z, q_j...]
// - Tangent velocity        v = [v_x, v_y, v_z, w_x, w_y, w_z, dq_j...]
inline constexpr int kBaseTranslationDim = 3;
inline constexpr int kBaseQuaternionDim = 4;
inline constexpr int kFloatingBaseConfigDim = kBaseTranslationDim + kBaseQuaternionDim;
inline constexpr int kFloatingBaseTangentDim = 6;
static_assert(kFloatingBaseConfigDim == 7);
static_assert(kFloatingBaseTangentDim == 6);

// Pinocchio quaternion index layout inside q.head<7>()
inline constexpr int kPinQuatXIdx = 3;
inline constexpr int kPinQuatYIdx = 4;
inline constexpr int kPinQuatZIdx = 5;
inline constexpr int kPinQuatWIdx = 6;

// HT-MR quaternion index layout inside q.head<7>()
inline constexpr int kHtmrQuatWIdx = 3;
inline constexpr int kHtmrQuatXIdx = 4;
inline constexpr int kHtmrQuatYIdx = 5;
inline constexpr int kHtmrQuatZIdx = 6;

// 6D spatial wrench [fx, fy, fz, tx, ty, tz]^T and 17-row rectangular CWC
inline constexpr int kSpatialWrenchDim = 6;
inline constexpr int kBipedalWrenchDim = 2 * kSpatialWrenchDim;
inline constexpr int kCwcRowCount = 17;
inline constexpr int kStanceFootIneqRows = kCwcRowCount + 1;  // 17 CWC + 1 fz_max bound
static_assert(kBipedalWrenchDim == 12);
static_assert(kStanceFootIneqRows == 18);

// Minimum wrist rotational DoFs required to enable wrist SO(3) orientation tracking
inline constexpr int kMinWristOrientationDofs = 3;
inline constexpr int kAnkleOnlyEndEffectors = 2;
inline constexpr int kFullBodyEndEffectors = 4;

// Canonical 14 robot keyframe link roles and 16 human skeleton roles
inline constexpr std::size_t kRobotKeyframeRoleCount = 14;
inline constexpr std::size_t kHumanKeyframeRoleCount = 16;

// Standard physical & numerical constants
inline constexpr double kStandardGravityMps2 = 9.81;
inline constexpr double kMinCharacteristicWeightN = 50.0;
inline constexpr double kIpoptUnbounded = 1e19;
inline constexpr double kMinFpsFloor = 1e-6;

}  // namespace htmr::spark
