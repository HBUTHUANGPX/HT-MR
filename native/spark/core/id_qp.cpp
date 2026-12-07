#include "spark/core/id_qp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <elastiqp/elastiqp.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/spatial.hpp>

#include "spark/math/cwc.hpp"

namespace htmr::spark {

IdQpTrajectory solve_stage2b_id_qp(const RobotSpec& robot, const KtoTrajectory& kto,
                                   const FootContactSchedule& contacts, const IdQpOptions& opts,
                                   StageObserver* observer) {
  opts.validate();
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = kto.q_pin.size();
  if (observer) observer->on_stage_begin("id_qp", T);

  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  const int nx = nv + nj + kBipedalWrenchDim;  // [a (nv), tau_j (nj), w_l (6), w_r (6)]
  const int ia = 0;
  const int itau = nv;
  const int iwl = nv + nj;
  const int iwr = nv + nj + kSpatialWrenchDim;

  IdQpTrajectory out;
  out.fps = kto.fps;
  out.a.assign(T, Eigen::VectorXd::Zero(nv));
  out.tau_j.assign(T, Eigen::VectorXd::Zero(nj));
  out.w_l.assign(T, Eigen::Matrix<double, kSpatialWrenchDim, 1>::Zero());
  out.w_r.assign(T, Eigen::Matrix<double, kSpatialWrenchDim, 1>::Zero());
  if (T == 0) {
    if (observer) observer->on_stage_end("id_qp", 0.0);
    return out;
  }

  const auto C_left = build_cwc_matrix(robot.left_foot_box.half_length_x,
                                       robot.left_foot_box.half_width_y, robot.friction_mu);
  const auto C_right = build_cwc_matrix(robot.right_foot_box.half_length_x,
                                        robot.right_foot_box.half_width_y, robot.friction_mu);

  pinocchio::Data data(robot.model);
  const Eigen::VectorXd zero_a = Eigen::VectorXd::Zero(nv);

  // Preallocate all frame-loop buffers once (4 contact-mode shapes for A/b/G/h/pen -> zero hot-path
  // mallocs)
  Eigen::MatrixXd Jl_loc(kSpatialWrenchDim, nv);
  Eigen::MatrixXd Jr_loc(kSpatialWrenchDim, nv);
  Eigen::MatrixXd Jl_lwa(kSpatialWrenchDim, nv);
  Eigen::MatrixXd Jr_lwa(kSpatialWrenchDim, nv);
  Eigen::MatrixXd Q(nx, nx);
  Eigen::VectorXd c(nx);
  Eigen::VectorXd gen_tau = Eigen::VectorXd::Zero(nv);
  Eigen::VectorXd eom_res(nv);

  struct ContactModeWorkspace {
    Eigen::MatrixXd A;
    Eigen::VectorXd b;
    Eigen::MatrixXd G;
    Eigen::VectorXd h;
    Eigen::VectorXd pen;
  };
  ContactModeWorkspace mode_ws[4];
  for (unsigned int mask = 0U; mask < 4U; ++mask) {
    const bool lc = (mask & 1U) != 0U;
    const bool rc = (mask & 2U) != 0U;
    const int n_eq = nv + (lc ? 0 : kSpatialWrenchDim) + (rc ? 0 : kSpatialWrenchDim);
    const int n_ineq = 2 * nj + (lc ? kStanceFootIneqRows : 0) + (rc ? kStanceFootIneqRows : 0);
    auto& ws = mode_ws[mask];
    ws.A = Eigen::MatrixXd::Zero(n_eq, nx);
    ws.b = Eigen::VectorXd::Zero(n_eq);
    ws.G = Eigen::MatrixXd::Zero(n_ineq, nx);
    ws.h = Eigen::VectorXd::Zero(n_ineq);
    ws.pen = Eigen::VectorXd::Constant(n_ineq, opts.hard_ineq_penalty);

    // Pre-fill constant blocks in A and G/h
    ws.A.block(kFloatingBaseTangentDim, itau, nj, nj) = -Eigen::MatrixXd::Identity(nj, nj);
    int eq_row = nv;
    if (!lc) {
      ws.A.block(eq_row, iwl, kSpatialWrenchDim, kSpatialWrenchDim).setIdentity();
      eq_row += kSpatialWrenchDim;
    }
    if (!rc) {
      ws.A.block(eq_row, iwr, kSpatialWrenchDim, kSpatialWrenchDim).setIdentity();
    }

    int ir = 0;
    for (int j = 0; j < nj; ++j) {
      ws.G(ir, itau + j) = +1.0;
      ws.h[ir++] = robot.tau_limit[j];
      ws.G(ir, itau + j) = -1.0;
      ws.h[ir++] = robot.tau_limit[j];
    }
    if (lc) {
      ws.G.block<kCwcRowCount, kSpatialWrenchDim>(ir, iwl) = C_left;
      ir += kCwcRowCount;
      ws.G(ir, iwl + 2) = +1.0;
      ws.h[ir++] = opts.max_normal_force;
    }
    if (rc) {
      ws.G.block<kCwcRowCount, kSpatialWrenchDim>(ir, iwr) = C_right;
      ir += kCwcRowCount;
      ws.G(ir, iwr + 2) = +1.0;
      ws.h[ir++] = opts.max_normal_force;
    }
  }

  elastiqp::Solver qp;
  qp.settings.eps_abs = opts.qp_eps_abs;
  qp.settings.max_iter = opts.qp_max_iter;

  double sum_sq_stance_acc = 0.0;
  std::size_t count_stance_acc = 0;

  for (std::size_t k = 0; k < T; ++k) {
    const auto& q = kto.q_pin[k];
    const auto& v = kto.v[k];
    const auto& a_ref = kto.a[k];
    const bool l_contact = (contacts.left[k] != ContactPhase::Swing);
    const bool r_contact = (contacts.right[k] != ContactPhase::Swing);
    const unsigned int mask = (l_contact ? 1U : 0U) | (r_contact ? 2U : 0U);
    auto& ws = mode_ws[mask];

    pinocchio::crba(robot.model, data, q);
    data.M.triangularView<Eigen::StrictlyLower>() =
        data.M.transpose().triangularView<Eigen::StrictlyLower>();
    pinocchio::nonLinearEffects(robot.model, data, q, v);

    pinocchio::computeJointJacobians(robot.model, data, q);
    pinocchio::forwardKinematics(robot.model, data, q, v, zero_a);
    pinocchio::updateFramePlacements(robot.model, data);

    Jl_loc.setZero();
    Jr_loc.setZero();
    Jl_lwa.setZero();
    Jr_lwa.setZero();
    pinocchio::getFrameJacobian(robot.model, data, robot.left_sole_frame, pinocchio::LOCAL, Jl_loc);
    pinocchio::getFrameJacobian(robot.model, data, robot.right_sole_frame, pinocchio::LOCAL,
                                Jr_loc);
    pinocchio::getFrameJacobian(robot.model, data, robot.left_sole_frame,
                                pinocchio::LOCAL_WORLD_ALIGNED, Jl_lwa);
    pinocchio::getFrameJacobian(robot.model, data, robot.right_sole_frame,
                                pinocchio::LOCAL_WORLD_ALIGNED, Jr_lwa);

    const Eigen::Matrix<double, kSpatialWrenchDim, 1> drift_l =
        pinocchio::getFrameClassicalAcceleration(robot.model, data, robot.left_sole_frame,
                                                 pinocchio::LOCAL_WORLD_ALIGNED)
            .toVector();
    const Eigen::Matrix<double, kSpatialWrenchDim, 1> drift_r =
        pinocchio::getFrameClassicalAcceleration(robot.model, data, robot.right_sole_frame,
                                                 pinocchio::LOCAL_WORLD_ALIGNED)
            .toVector();

    Q.setZero();
    c.setZero();
    Q.diagonal().segment<kFloatingBaseTangentDim>(ia).setConstant(2.0 * opts.w_base_acc);
    Q.diagonal().segment(ia + kFloatingBaseTangentDim, nj).setConstant(2.0 * opts.w_joint_acc);
    c.segment<kFloatingBaseTangentDim>(ia) =
        -2.0 * opts.w_base_acc * a_ref.head<kFloatingBaseTangentDim>();
    c.segment(ia + kFloatingBaseTangentDim, nj) = -2.0 * opts.w_joint_acc * a_ref.tail(nj);

    Q.diagonal().segment(itau, nj).setConstant(2.0 * opts.w_torque);
    Q.diagonal().segment<3>(iwl).setConstant(2.0 * opts.w_wrench_force);
    Q.diagonal().segment<3>(iwl + 3).setConstant(2.0 * opts.w_wrench_torque);
    Q.diagonal().segment<3>(iwr).setConstant(2.0 * opts.w_wrench_force);
    Q.diagonal().segment<3>(iwr + 3).setConstant(2.0 * opts.w_wrench_torque);

    if (l_contact) {
      Q.block(ia, ia, nv, nv).noalias() +=
          (2.0 * opts.w_stance_acc) * (Jl_lwa.transpose() * Jl_lwa);
      c.segment(ia, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jl_lwa.transpose() * drift_l);
    }
    if (r_contact) {
      Q.block(ia, ia, nv, nv).noalias() +=
          (2.0 * opts.w_stance_acc) * (Jr_lwa.transpose() * Jr_lwa);
      c.segment(ia, nv).noalias() += (2.0 * opts.w_stance_acc) * (Jr_lwa.transpose() * drift_r);
    }

    ws.A.block(0, ia, nv, nv) = data.M;
    if (l_contact) ws.A.block(0, iwl, nv, kSpatialWrenchDim) = -Jl_loc.transpose();
    if (r_contact) ws.A.block(0, iwr, nv, kSpatialWrenchDim) = -Jr_loc.transpose();
    ws.b.head(nv) = -data.nle;

    qp.setup(Q, c, ws.A, ws.b, ws.G, ws.h, ws.pen);
    const auto& sol = qp.solve();
    if (sol.status == elastiqp::Status::kSolved || sol.x.size() == nx) {
      ++out.metrics.solved_frames;
      out.a[k] = sol.x.segment(ia, nv);
      out.tau_j[k] = sol.x.segment(itau, nj);
      if (l_contact) out.w_l[k] = sol.x.segment<kSpatialWrenchDim>(iwl);
      if (r_contact) out.w_r[k] = sol.x.segment<kSpatialWrenchDim>(iwr);
    }

    gen_tau.head<kFloatingBaseTangentDim>().setZero();
    gen_tau.tail(nj) = out.tau_j[k];
    eom_res.noalias() = data.M * out.a[k];
    eom_res += data.nle - gen_tau;
    eom_res.noalias() -= Jl_loc.transpose() * out.w_l[k];
    eom_res.noalias() -= Jr_loc.transpose() * out.w_r[k];
    out.metrics.max_eom_residual =
        std::max(out.metrics.max_eom_residual, eom_res.lpNorm<Eigen::Infinity>());

    if (l_contact) {
      out.metrics.max_cwc_violation =
          std::max(out.metrics.max_cwc_violation, max_cwc_violation(out.w_l[k], C_left));
      sum_sq_stance_acc += (Jl_lwa * out.a[k] + drift_l).squaredNorm();
      ++count_stance_acc;
    } else {
      out.metrics.max_swing_wrench =
          std::max(out.metrics.max_swing_wrench, out.w_l[k].lpNorm<Eigen::Infinity>());
    }

    if (r_contact) {
      out.metrics.max_cwc_violation =
          std::max(out.metrics.max_cwc_violation, max_cwc_violation(out.w_r[k], C_right));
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
  if (observer) observer->on_stage_end("id_qp", out.metrics.solve_seconds);
  return out;
}

}  // namespace htmr::spark
