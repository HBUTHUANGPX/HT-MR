#include "id_qp.hpp"
#include <elastiqp/elastiqp.hpp>
#include <pinocchio/spatial.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace htmr::spark {

IdQpTrajectory solve_stage2b_id_qp(const RobotSpec& robot,
                                   const KtoTrajectory& kto,
                                   const FootContactSchedule& contacts,
                                   const IdQpOptions& opts) {
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = kto.q_pin.size();
  const int nv = robot.model.nv;
  const int nj = nv - 6;
  const int nx = nv + nj + 12;  // [a (nv), tau_j (nj), w_l (6), w_r (6)]
  const int ia = 0;
  const int itau = nv;
  const int iwl = nv + nj;
  const int iwr = nv + nj + 6;

  IdQpTrajectory out;
  out.fps = kto.fps;
  out.a.assign(T, Eigen::VectorXd::Zero(nv));
  out.tau_j.assign(T, Eigen::VectorXd::Zero(nj));
  out.w_l.assign(T, Eigen::Matrix<double, 6, 1>::Zero());
  out.w_r.assign(T, Eigen::Matrix<double, 6, 1>::Zero());
  if (T == 0) return out;

  const auto C_left = build_cwc_matrix(
      robot.left_foot_box.half_length_x, robot.left_foot_box.half_width_y, robot.friction_mu);
  const auto C_right = build_cwc_matrix(
      robot.right_foot_box.half_length_x, robot.right_foot_box.half_width_y, robot.friction_mu);

  pinocchio::Data data(robot.model);
  const Eigen::VectorXd zero_a = Eigen::VectorXd::Zero(nv);
  Eigen::MatrixXd Jl_loc(6, nv), Jr_loc(6, nv), Jl_lwa(6, nv), Jr_lwa(6, nv);

  elastiqp::Solver qp;
  qp.settings.eps_abs = 1e-7;
  qp.settings.max_iter = 2000;

  double sum_sq_stance_acc = 0.0;
  std::size_t count_stance_acc = 0;

  for (std::size_t k = 0; k < T; ++k) {
    const auto& q = kto.q_pin[k];
    const auto& v = kto.v[k];
    const auto& a_ref = kto.a[k];
    const bool l_contact = (contacts.left[k] != ContactPhase::Swing);
    const bool r_contact = (contacts.right[k] != ContactPhase::Swing);

    // Mass matrix M(q) and nonlinear bias H(q, v)
    pinocchio::crba(robot.model, data, q);
    data.M.triangularView<Eigen::StrictlyLower>() =
        data.M.transpose().triangularView<Eigen::StrictlyLower>();
    const Eigen::MatrixXd M = data.M;
    const Eigen::VectorXd H = pinocchio::nonLinearEffects(robot.model, data, q, v);

    // Frame Jacobians & drift accelerations J_dot * v (via FK with zero acceleration)
    pinocchio::computeJointJacobians(robot.model, data, q);
    pinocchio::forwardKinematics(robot.model, data, q, v, zero_a);
    pinocchio::updateFramePlacements(robot.model, data);

    Jl_loc.setZero();
    Jr_loc.setZero();
    Jl_lwa.setZero();
    Jr_lwa.setZero();
    pinocchio::getFrameJacobian(robot.model, data, robot.left_sole_frame, pinocchio::LOCAL, Jl_loc);
    pinocchio::getFrameJacobian(
        robot.model, data, robot.right_sole_frame, pinocchio::LOCAL, Jr_loc);
    pinocchio::getFrameJacobian(
        robot.model, data, robot.left_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED, Jl_lwa);
    pinocchio::getFrameJacobian(
        robot.model, data, robot.right_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED, Jr_lwa);

    const Eigen::Matrix<double, 6, 1> drift_l =
        pinocchio::getFrameClassicalAcceleration(
            robot.model, data, robot.left_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED)
            .toVector();
    const Eigen::Matrix<double, 6, 1> drift_r =
        pinocchio::getFrameClassicalAcceleration(
            robot.model, data, robot.right_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED)
            .toVector();

    // Quadratic cost: 0.5 x^T Q x + c^T x (SPARK Eq. 15 + stance acceleration Eq. 19)
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nx, nx);
    Eigen::VectorXd c = Eigen::VectorXd::Zero(nx);
    Q.diagonal().segment<6>(ia).setConstant(2.0 * opts.w_base_acc);
    Q.diagonal().segment(ia + 6, nj).setConstant(2.0 * opts.w_joint_acc);
    c.segment<6>(ia) = -2.0 * opts.w_base_acc * a_ref.head<6>();
    c.segment(ia + 6, nj) = -2.0 * opts.w_joint_acc * a_ref.tail(nj);

    Q.diagonal().segment(itau, nj).setConstant(2.0 * opts.w_torque);
    Q.diagonal().segment<3>(iwl).setConstant(2.0 * opts.w_wrench_force);
    Q.diagonal().segment<3>(iwl + 3).setConstant(2.0 * opts.w_wrench_torque);
    Q.diagonal().segment<3>(iwr).setConstant(2.0 * opts.w_wrench_force);
    Q.diagonal().segment<3>(iwr + 3).setConstant(2.0 * opts.w_wrench_torque);

    if (l_contact) {
      Q.block(ia, ia, nv, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jl_lwa.transpose() * Jl_lwa);
      c.segment(ia, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jl_lwa.transpose() * drift_l);
    }
    if (r_contact) {
      Q.block(ia, ia, nv, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jr_lwa.transpose() * Jr_lwa);
      c.segment(ia, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jr_lwa.transpose() * drift_r);
    }

    // Equality constraints A x = b:
    // 1) Floating-base EoM (Eq. 16): M a - S^T tau_j - sum_{stance} J_i^T w_i = -H
    // 2) Swing zero-wrench (Eq. 17): w_swing = 0
    const int n_eq = nv + (l_contact ? 0 : 6) + (r_contact ? 0 : 6);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n_eq, nx);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(n_eq);
    A.block(0, ia, nv, nv) = M;
    A.block(6, itau, nj, nj) = -Eigen::MatrixXd::Identity(nj, nj);
    if (l_contact) A.block(0, iwl, nv, 6) = -Jl_loc.transpose();
    if (r_contact) A.block(0, iwr, nv, 6) = -Jr_loc.transpose();
    b.head(nv) = -H;

    int eq_row = nv;
    if (!l_contact) {
      A.block(eq_row, iwl, 6, 6) = Eigen::Matrix<double, 6, 6>::Identity();
      eq_row += 6;
    }
    if (!r_contact) {
      A.block(eq_row, iwr, 6, 6) = Eigen::Matrix<double, 6, 6>::Identity();
      eq_row += 6;
    }

    // Inequality constraints G x <= h:
    // 1) Torque box limits -tau_max <= tau_j <= tau_max (2*nj rows, Eq. 20)
    // 2) Stance 17-row CWC + normal force upper bound fz <= max_normal_force (18 rows per stance foot)
    const int n_ineq = 2 * nj + (l_contact ? 18 : 0) + (r_contact ? 18 : 0);
    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(n_ineq, nx);
    Eigen::VectorXd h = Eigen::VectorXd::Zero(n_ineq);
    int ir = 0;
    for (int j = 0; j < nj; ++j) {
      G(ir, itau + j) = +1.0;
      h[ir++] = robot.tau_limit[j];
      G(ir, itau + j) = -1.0;
      h[ir++] = robot.tau_limit[j];
    }
    if (l_contact) {
      G.block<17, 6>(ir, iwl) = C_left;
      ir += 17;
      G(ir, iwl + 2) = +1.0;
      h[ir++] = opts.max_normal_force;
    }
    if (r_contact) {
      G.block<17, 6>(ir, iwr) = C_right;
      ir += 17;
      G(ir, iwr + 2) = +1.0;
      h[ir++] = opts.max_normal_force;
    }

    const Eigen::VectorXd pen = Eigen::VectorXd::Constant(n_ineq, opts.hard_ineq_penalty);
    qp.setup(Q, c, A, b, G, h, pen);
    const auto& sol = qp.solve();
    if (sol.status == elastiqp::Status::kSolved || sol.x.size() == nx) {
      ++out.metrics.solved_frames;
      out.a[k] = sol.x.segment(ia, nv);
      out.tau_j[k] = sol.x.segment(itau, nj);
      if (l_contact) out.w_l[k] = sol.x.segment<6>(iwl);
      if (r_contact) out.w_r[k] = sol.x.segment<6>(iwr);
    }

    // Record exact physical diagnostics
    Eigen::VectorXd gen_tau = Eigen::VectorXd::Zero(nv);
    gen_tau.tail(nj) = out.tau_j[k];
    const Eigen::VectorXd eom_res =
        M * out.a[k] + H - gen_tau - Jl_loc.transpose() * out.w_l[k] - Jr_loc.transpose() * out.w_r[k];
    out.metrics.max_eom_residual =
        std::max(out.metrics.max_eom_residual, eom_res.lpNorm<Eigen::Infinity>());

    if (l_contact) {
      out.metrics.max_cwc_violation = std::max(
          out.metrics.max_cwc_violation,
          max_cwc_violation(out.w_l[k], robot.left_foot_box.half_length_x,
                            robot.left_foot_box.half_width_y, robot.friction_mu));
      sum_sq_stance_acc += (Jl_lwa * out.a[k] + drift_l).squaredNorm();
      ++count_stance_acc;
    } else {
      out.metrics.max_swing_wrench =
          std::max(out.metrics.max_swing_wrench, out.w_l[k].lpNorm<Eigen::Infinity>());
    }

    if (r_contact) {
      out.metrics.max_cwc_violation = std::max(
          out.metrics.max_cwc_violation,
          max_cwc_violation(out.w_r[k], robot.right_foot_box.half_length_x,
                            robot.right_foot_box.half_width_y, robot.friction_mu));
      sum_sq_stance_acc += (Jr_lwa * out.a[k] + drift_r).squaredNorm();
      ++count_stance_acc;
    } else {
      out.metrics.max_swing_wrench =
          std::max(out.metrics.max_swing_wrench, out.w_r[k].lpNorm<Eigen::Infinity>());
    }

    for (int j = 0; j < nj; ++j) {
      const double tj = std::abs(out.tau_j[k][j]);
      out.metrics.max_torque_violation =
          std::max(out.metrics.max_torque_violation, tj - robot.tau_limit[j]);
      if (robot.tau_limit[j] > 1e-6) {
        out.metrics.max_torque_ratio =
            std::max(out.metrics.max_torque_ratio, tj / robot.tau_limit[j]);
      }
    }
  }

  if (count_stance_acc > 0) {
    out.metrics.rms_stance_acc =
        std::sqrt(sum_sq_stance_acc / static_cast<double>(count_stance_acc));
  }
  out.metrics.solve_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  return out;
}

}  // namespace htmr::spark
