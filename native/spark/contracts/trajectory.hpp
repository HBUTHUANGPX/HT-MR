#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <string_view>
#include <vector>

#include "spark/contracts/constants.hpp"

namespace htmr::spark {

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
  std::vector<Eigen::VectorXd> q_pin;  // length T, nq = 7 + nj
  Eigen::MatrixXd q_htmr;              // T x (7 + nj)
  IkMetrics metrics;
};

struct KtoMetrics {
  double max_kin_defect = 0.0;
  double min_foot_z_m = 0.0;
  double max_stance_vel_mps = 0.0;
  double max_stance_omega_rps = 0.0;
  double max_first_contact_tilt_deg = 0.0;
  double min_collision_margin_m = 0.0;
  double max_pos_limit_violation = 0.0;
  double max_vel_limit_violation = 0.0;
  double solve_seconds = 0.0;
  int windows_solved = 0;
  bool all_converged = true;
};

struct KtoTrajectory {
  double fps = 30.0;
  std::vector<Eigen::VectorXd> q_pin;
  std::vector<Eigen::VectorXd> v;
  std::vector<Eigen::VectorXd> a;
  Eigen::MatrixXd q_htmr;
  KtoMetrics metrics;
};

struct IdQpMetrics {
  double max_eom_residual = 0.0;
  double max_cwc_violation = 0.0;
  double max_swing_wrench = 0.0;
  double max_torque_violation = 0.0;
  double max_torque_ratio = 0.0;
  double rms_stance_acc = 0.0;
  double solve_seconds = 0.0;
  int solved_frames = 0;
};

struct IdQpTrajectory {
  double fps = 30.0;
  std::vector<Eigen::VectorXd> a;
  std::vector<Eigen::VectorXd> tau_j;
  std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>> w_l;
  std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>> w_r;
  IdQpMetrics metrics;
};

struct KdtoMetrics {
  double max_vel_defect = 0.0;
  double max_kin_defect = 0.0;
  double max_eom_residual = 0.0;
  double max_cwc_violation = 0.0;
  double max_swing_wrench = 0.0;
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
  std::vector<Eigen::VectorXd> q_pin;
  std::vector<Eigen::VectorXd> v;
  std::vector<Eigen::VectorXd> a;
  std::vector<Eigen::VectorXd> tau_j;
  std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>> w_l;
  std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>> w_r;
  Eigen::MatrixXd q_htmr;
  KdtoMetrics metrics;
};

// Non-intrusive stage telemetry observer (Rule 6)
class StageObserver {
 public:
  virtual ~StageObserver() = default;
  virtual void on_stage_begin(std::string_view stage_name, std::size_t num_frames) {
    (void)stage_name;
    (void)num_frames;
  }
  virtual void on_window_complete(std::string_view stage_name, int window_index,
                                  std::size_t start_frame, std::size_t end_frame, bool converged) {
    (void)stage_name;
    (void)window_index;
    (void)start_frame;
    (void)end_frame;
    (void)converged;
  }
  virtual void on_stage_end(std::string_view stage_name, double elapsed_seconds) {
    (void)stage_name;
    (void)elapsed_seconds;
  }
};

}  // namespace htmr::spark
