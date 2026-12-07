#pragma once
#include "motion_io.hpp"
#include "robot_spec.hpp"
#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace htmr::spark {

struct KtoOptions {
  // Objective weights (SPARK Eq. 10)
  double w_base_pos = 40.0;
  double w_base_rot = 20.0;
  double w_joint_pos = 10.0;
  double w_base_vel = 1.0;
  double w_joint_vel = 0.5;
  double w_base_acc = 1e-3;
  double w_joint_acc = 5e-4;

  // Contact & solver tolerances (SPARK Eq. 12-14)
  double swing_min_z = 0.0;
  double flat_cos_tol = 2e-4;  // R_zz >= 1 - flat_cos_tol (~1.1 deg)
  bool enable_self_collision = true;

  int max_iter = 200;
  double ipopt_tol = 1e-4;
  std::size_t window_size = 180;
  std::size_t window_overlap = 20;
};

struct KtoMetrics {
  double max_kin_defect = 0.0;
  double min_foot_z_m = 0.0;            // < 0 means ground penetration
  double max_stance_vel_mps = 0.0;      // linear foot speed during stance
  double max_stance_omega_rps = 0.0;    // angular foot speed during stance
  double max_first_contact_tilt_deg = 0.0;
  double min_collision_margin_m = 0.0;  // min (||pa - pb|| - d_min)
  double max_pos_limit_violation = 0.0;
  double max_vel_limit_violation = 0.0;
  double solve_seconds = 0.0;
  int windows_solved = 0;
  bool all_converged = true;
};

struct KtoTrajectory {
  double fps = 30.0;
  std::vector<Eigen::VectorXd> q_pin;  // length T, each nq = 7 + nj
  std::vector<Eigen::VectorXd> v;      // length T, each nv = 6 + nj
  std::vector<Eigen::VectorXd> a;      // length T, each nv = 6 + nj
  Eigen::MatrixXd q_htmr;              // T x (7 + nj)
  KtoMetrics metrics;
};

// Finite-difference check helper for KTO window constraint Jacobian (used by tests).
double check_kto_jacobian_fd(const RobotSpec& robot,
                             const std::vector<Eigen::VectorXd>& q_ref,
                             const FootContactSchedule& contacts,
                             double fps,
                             const KtoOptions& opts = {});

KtoMetrics evaluate_kto_metrics(const RobotSpec& robot,
                                const std::vector<Eigen::VectorXd>& q_pin,
                                const std::vector<Eigen::VectorXd>& v,
                                const FootContactSchedule& contacts,
                                double fps,
                                double solve_seconds = 0.0);

KtoTrajectory solve_stage2a_kto(const RobotSpec& robot,
                                const std::vector<Eigen::VectorXd>& q_ik,
                                const FootContactSchedule& contacts,
                                double fps,
                                const KtoOptions& opts = {});

}  // namespace htmr::spark
