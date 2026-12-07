#pragma once
#include "cwc.hpp"
#include "id_qp.hpp"
#include "kto.hpp"
#include "robot_spec.hpp"
#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace htmr::spark {

struct KdtoOptions {
  // Objective weights (SPARK Eq. 21)
  double w_base_pos = 30.0;
  double w_base_rot = 15.0;
  double w_joint_pos = 10.0;
  double w_base_vel = 1.0;
  double w_joint_vel = 0.5;
  double w_base_acc = 1e-2;
  double w_joint_acc = 5e-3;
  double w_torque = 1e-4;
  double w_wrench_force = 1e-5;
  double w_wrench_torque = 1e-4;

  // Contact, collision & solver tolerances
  double swing_min_z = 0.0;
  double flat_cos_tol = 2e-4;
  double max_normal_force = 2500.0;
  bool enable_self_collision = true;

  int max_iter = 220;
  double ipopt_tol = 1e-4;
  std::size_t window_size = 120;
  std::size_t window_overlap = 15;
};

struct KdtoMetrics {
  double max_vel_defect = 0.0;          // ||v[k+1] - v[k] - a[k] dt||_inf
  double max_kin_defect = 0.0;          // ||diff(integrate(q[k], v[k+1] dt), q[k+1])||_inf
  double max_eom_residual = 0.0;        // ||M a + H - S^T tau - J^T w||_inf
  double max_cwc_violation = 0.0;       // max positive entry of C_cwc * w
  double max_swing_wrench = 0.0;        // ||w_swing||_inf
  double min_foot_z_m = 0.0;
  double max_stance_slip_mps = 0.0;
  double max_stance_omega_rps = 0.0;
  double min_collision_margin_m = 0.0;
  double max_pos_limit_violation = 0.0;
  double max_vel_limit_violation = 0.0;
  double max_torque_violation = 0.0;
  double max_torque_ratio = 0.0;
  double solve_seconds = 0.0;
  int windows_solved = 0;
  bool all_converged = true;
};

struct KdtoTrajectory {
  double fps = 30.0;
  std::vector<Eigen::VectorXd> q_pin;            // length T, nq = 7 + nj
  std::vector<Eigen::VectorXd> v;                // length T, nv = 6 + nj
  std::vector<Eigen::VectorXd> a;                // length T, nv = 6 + nj
  std::vector<Eigen::VectorXd> tau_j;            // length T, nj
  std::vector<Eigen::Matrix<double, 6, 1>> w_l;  // length T, 6
  std::vector<Eigen::Matrix<double, 6, 1>> w_r;  // length T, 6
  Eigen::MatrixXd q_htmr;                        // T x (7 + nj)
  KdtoMetrics metrics;
};

// Analytical vs central-FD Jacobian verification for full KDTO (Eq. 21).
double check_kdto_jacobian_fd(const RobotSpec& robot,
                              const KtoTrajectory& kto,
                              const IdQpTrajectory& id,
                              const FootContactSchedule& contacts,
                              const KdtoOptions& opts = {});

KdtoMetrics evaluate_kdto_metrics(const RobotSpec& robot,
                                  const KdtoTrajectory& traj,
                                  const FootContactSchedule& contacts,
                                  double solve_seconds = 0.0);

KdtoTrajectory solve_stage2c_kdto(const RobotSpec& robot,
                                  const std::vector<Eigen::VectorXd>& q_ik,
                                  const KtoTrajectory& kto,
                                  const IdQpTrajectory& id,
                                  const FootContactSchedule& contacts,
                                  const KdtoOptions& opts = {});

}  // namespace htmr::spark
