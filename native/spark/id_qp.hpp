#pragma once
#include "cwc.hpp"
#include "kto.hpp"
#include "robot_spec.hpp"
#include <Eigen/Core>
#include <vector>

namespace htmr::spark {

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
};

struct IdQpMetrics {
  double max_eom_residual = 0.0;       // ||M a + H - S^T tau - J^T w||_inf
  double max_cwc_violation = 0.0;      // max positive entry of C_cwc * w
  double max_swing_wrench = 0.0;       // ||w_swing||_inf
  double max_torque_violation = 0.0;   // max(|tau_j| - tau_max, 0)
  double max_torque_ratio = 0.0;       // max(|tau_j| / tau_max)
  double rms_stance_acc = 0.0;         // RMS ||J_c a + dJ_c v||
  double solve_seconds = 0.0;
  int solved_frames = 0;
};

struct IdQpTrajectory {
  double fps = 30.0;
  std::vector<Eigen::VectorXd> a;               // length T, nv
  std::vector<Eigen::VectorXd> tau_j;           // length T, nj
  std::vector<Eigen::Matrix<double, 6, 1>> w_l; // length T, local left sole wrench
  std::vector<Eigen::Matrix<double, 6, 1>> w_r; // length T, local right sole wrench
  IdQpMetrics metrics;
};

IdQpTrajectory solve_stage2b_id_qp(const RobotSpec& robot,
                                   const KtoTrajectory& kto,
                                   const FootContactSchedule& contacts,
                                   const IdQpOptions& opts = {});

}  // namespace htmr::spark
