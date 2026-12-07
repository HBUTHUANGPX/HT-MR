#pragma once

#include <cstddef>

namespace htmr::spark {

struct IkOptions {
  // SPARK Sec. V-A: uniform tracking weights = 1.0 on positions and EE orientations
  double w_pos = 1.0;
  double w_rot = 1.0;
  double w_pelvis_rot = 0.25;
  double w_joint_reg = 2e-3;
  double w_posture_reg = 3e-3;
  double base_damping = 1e-5;
  int max_iters_first_frame = 60;
  int max_iters_per_frame = 15;
  int line_search_max_steps = 8;
  double armijo_c1 = 1e-4;
  double fallback_step_scale = 0.1;
  double qp_eps_abs = 1e-7;
  int qp_max_iter = 500;
  double step_tol = 1e-5;

  void validate() const;
};

struct NlpTrustRegionConfig {
  double base_pos_bound_m = 1.5;
  double base_rot_bound_rad = 2.0;
  double base_vel_bound = 25.0;
  double max_wrench_torque_nm = 500.0;

  void validate() const;
};

struct IpoptSolverConfig {
  int lbfgs_history = 20;
  double acceptable_tol = 10.0;
  double acceptable_constr_viol_tol = 1e-5;
  double acceptable_dual_inf_tol = 1e2;
  double acceptable_compl_inf_tol = 1e1;
  double acceptable_obj_change_tol = 1e-3;
  int acceptable_iter = 4;

  void validate() const;
};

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
  std::size_t min_window_size = 10;
  std::size_t tail_merge_extra = 4;

  NlpTrustRegionConfig trust_region{};
  IpoptSolverConfig ipopt{};

  void validate() const;
};

struct IdQpOptions {
  // Objective weights (SPARK Eq. 15)
  double w_base_acc = 10.0;
  double w_joint_acc = 10.0;
  double w_torque = 1e-3;
  double w_wrench_force = 1e-4;
  double w_wrench_torque = 1e-3;

  // Weight / penalty on stance contact zero-acceleration (Eq. 19)
  double w_stance_acc = 5e4;
  double hard_ineq_penalty = 1e6;
  double max_normal_force = 2500.0;
  double qp_eps_abs = 1e-7;
  int qp_max_iter = 2000;

  void validate() const;
};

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
  double ik_goal_blend = 0.25;

  // Contact, collision & solver tolerances
  double swing_min_z = 0.0;
  double flat_cos_tol = 2e-4;
  double max_normal_force = 2500.0;
  bool enable_self_collision = true;

  int max_iter = 220;
  double ipopt_tol = 1e-4;
  std::size_t window_size = 120;
  std::size_t window_overlap = 15;
  std::size_t min_window_size = 10;
  std::size_t tail_merge_extra = 4;

  // Primal feasibility acceptance thresholds when IPOPT hits max_iter
  double primal_accept_eom_tol = 1e-3;
  double primal_accept_kin_tol = 1e-4;
  double primal_accept_cwc_tol = 1e-4;
  double primal_accept_torque_tol = 1e-3;

  NlpTrustRegionConfig trust_region{};
  IpoptSolverConfig ipopt{
      25,    // lbfgs_history
      20.0,  // acceptable_tol
      1e-6,  // acceptable_constr_viol_tol
      5e2,   // acceptable_dual_inf_tol
      2e1,   // acceptable_compl_inf_tol
      2e-3,  // acceptable_obj_change_tol
      4,     // acceptable_iter
  };

  void validate() const;
};

struct StandingAlignmentConfig {
  int max_iters = 15;
  double reg_weight = 0.05;
  double orientation_upright_weight = 5.0;
  double foot_task_weight = 50.0;
  double step_scale = 0.8;
  double step_tol = 1e-5;

  void validate() const;
};

}  // namespace htmr::spark
