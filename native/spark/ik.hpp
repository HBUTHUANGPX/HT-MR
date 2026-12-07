#pragma once
#include "human_urdf.hpp"
#include "robot_spec.hpp"
#include <Eigen/Core>
#include <vector>

namespace htmr::spark {

struct IkOptions {
  // SPARK Sec. V-A: uniform tracking weights = 1.0 on positions and EE orientations!
  double w_pos = 1.0;
  double w_rot = 1.0;
  double w_pelvis_rot = 0.25;
  double w_joint_reg = 2e-3;
  double w_posture_reg = 3e-3;
  double base_damping = 1e-5;
  int max_iters_first_frame = 60;
  int max_iters_per_frame = 15;
  double step_tol = 1e-5;
};

struct IkMetrics {
  double mpbpe_cm = 0.0;
  double max_pos_err_cm = 0.0;
  double mean_ee_rot_err_deg = 0.0;
  double max_joint_limit_violation = 0.0;
  double max_vel_limit_violation = 0.0;
  std::size_t nonfinite_count = 0;
  double solve_seconds = 0.0;
  double fps_throughput = 0.0;
};

struct IkResult {
  // Pinocchio-convention states q_pin[k] (size nq = 7 + nj)
  std::vector<Eigen::VectorXd> q_pin;
  // HT-MR convention matrix (T x nq): [px,py,pz, qw,qx,qy,qz, joints...]
  Eigen::MatrixXd q_htmr;
  IkMetrics metrics;
};

IkResult solve_stage1_ik(const RobotSpec& robot,
                         const CalibratedReference& ref,
                         const IkOptions& opts = {});

IkMetrics evaluate_kinematic_tracking(const RobotSpec& robot,
                                      const CalibratedReference& ref,
                                      const std::vector<Eigen::VectorXd>& q_pin,
                                      double solve_seconds = 0.0);

}  // namespace htmr::spark
