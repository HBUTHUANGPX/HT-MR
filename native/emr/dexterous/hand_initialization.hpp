#pragma once
#include "production_geometry.hpp"
namespace htmr::emr {
double hand_initializer_atan2(double y, double x);
Eigen::MatrixXd hand_initializer_axis_angles(const std::vector<Eigen::Matrix3d>&);
// RobotHand's production float32 buffers, promoted only at NumPy boundaries.
Eigen::Matrix3d hand_initializer_float_palm(const HandProductionGeometry&,
                                          const DexterousHandModel&);
// Full-clip Torch FK/einsum, preserving batch-dependent arithmetic dispatch.
Eigen::MatrixXd hand_initializer_float_apex(const HandProductionGeometry&,
                                          const DexterousHandModel&,
                                          const Eigen::MatrixXd& theta);
}
