#pragma once
#include "emr/kinematics/robot.hpp"
#include <array>
#include <limits>
#include <span>

namespace htmr::emr::hoi {
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;
using ArmColumns = std::array<std::array<int, 7>, 2>;
// All arm arrays are LEFT, RIGHT. Palm Jacobians alone are RIGHT, LEFT.
struct ArmGeometry {
  Vec3 shoulder = Vec3::Zero(), elbow = Vec3::Zero();
  Matrix shoulder_jacobian, elbow_jacobian; // 3 x n, world frame
};
struct ElbowFrame {
  std::array<ArmGeometry, 2> arms;
  std::array<Matrix, 2> palm_jacobians; // 6 x n: right, left
};
struct NormalBlock { Matrix H; Vector g; }; // H d = g; additions preserve prior contents
struct HipCentre { Eigen::Vector2d position; Matrix jacobian; };
struct KneeFrame {
  std::array<Vec3, 2> hip, knee, ankle, hip_lateral;
};
struct ElbowSchedule {
  double weight_cm = 0, free_scale = 1, bind_scale = 1;
  int start_iter = 0, hold_iters = 0, extra_iters = 0;
};
Vec3 unit(const Vec3&);
ArmColumns arm_columns(std::span<const std::string> names, std::span<const int> active, int nv_floating = 6);
std::array<int, 2> knee_columns(std::span<const std::string> names, std::span<const int> active, int nv_floating = 6);
Eigen::Matrix<double, 7, 1> palm_null_vector(const Matrix&);
Vec3 elbow_residual(const Vec3& shoulder, const Vec3& elbow, const Vec3& target);
Vec3 target_direction(const Vec3& human_direction, const Mat3& human_torso, const Mat3& robot_torso);
Eigen::Vector2d elbow_weights(const ElbowSchedule&, const Eigen::Vector2d& palm_blend_right_left, double soft_bind = 0);
// Returns residual norms in left/right order. A disabled/start iteration adds nothing.
Eigen::Vector2d add_elbow_rows(NormalBlock&, const ElbowFrame&, const ArmColumns&,
                               const std::array<Vec3, 2>& targets, const Eigen::Vector2d& weights);
Eigen::Vector2d add_scheduled_elbow_rows(NormalBlock&, const ElbowFrame&, const ArmColumns&,
    const std::array<Vec3, 2>& world_targets, const Eigen::Vector2d& palm_blend_right_left,
    const ElbowSchedule&, int iteration, int total_iterations, double soft_bind = 0);
double sagittal_flexion(const Vec3& hip, const Vec3& knee, const Vec3& ankle, const Vec3& lateral);
Matrix human_knee_flexion(std::span<const KneeFrame>, double sigma_frames = 2,
    const Eigen::Vector2d& q_min = Eigen::Vector2d::Constant(-std::numeric_limits<double>::infinity()),
    const Eigen::Vector2d& q_max = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()), double min_margin = .02);
void add_knee_rows(NormalBlock&, const Vector& y, const std::array<int, 2>& columns,
                   const Eigen::Vector2d& theta, double weight_deg);
void add_hip_centre_rows(NormalBlock&, const Eigen::Vector2d& position, const Matrix& jacobian,
                         const Eigen::Vector2d& target, double weight);
HipCentre hip_centre(const RobotKinematics&, const RobotPose&, std::span<const std::string> hip_links,
                     std::span<const int> active);
}
