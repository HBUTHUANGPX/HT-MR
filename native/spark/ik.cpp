#include "ik.hpp"
#include <elastiqp/elastiqp.hpp>
#include <pinocchio/spatial.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace htmr::spark {

IkMetrics evaluate_kinematic_tracking(const RobotSpec& robot,
                                      const CalibratedReference& ref,
                                      const std::vector<Eigen::VectorXd>& q_pin,
                                      double solve_seconds) {
  IkMetrics m;
  const std::size_t T = q_pin.size();
  if (T == 0) return m;
  const int nj = robot.model.nv - 6;
  const double dt = 1.0 / std::max(ref.fps, 1e-6);

  pinocchio::Data data(robot.model);
  double sum_pos_err = 0.0;
  std::size_t count_pos = 0;
  double sum_rot_deg = 0.0;
  std::size_t count_rot = 0;

  for (std::size_t k = 0; k < T; ++k) {
    const auto& q = q_pin[k];
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      if (!std::isfinite(q[i])) ++m.nonfinite_count;
    }
    const auto qj = q.tail(nj);
    for (int j = 0; j < nj; ++j) {
      m.max_joint_limit_violation = std::max(
          {m.max_joint_limit_violation, robot.q_lower[j] - qj[j], qj[j] - robot.q_upper[j]});
      if (k > 0) {
        const double dq = std::abs(qj[j] - q_pin[k - 1].tail(nj)[j]);
        const double vmax_step = robot.v_limit[j] * dt;
        m.max_vel_limit_violation = std::max(m.max_vel_limit_violation, dq - vmax_step);
      }
    }

    pinocchio::forwardKinematics(robot.model, data, q);
    pinocchio::updateFramePlacements(robot.model, data);

    for (const auto& kt : ref.targets) {
      const auto& oMf = data.oMf[kt.robot_frame];
      const double perr_cm = 100.0 * (oMf.translation() - kt.positions[k]).norm();
      sum_pos_err += perr_cm;
      m.max_pos_err_cm = std::max(m.max_pos_err_cm, perr_cm);
      ++count_pos;
      if (kt.track_orientation) {
        const Eigen::Vector3d rerr =
            pinocchio::log3(oMf.rotation().transpose() * kt.rotations[k]);
        sum_rot_deg += rerr.norm() * (180.0 / M_PI);
        ++count_rot;
      }
    }
  }

  m.mpbpe_cm = count_pos > 0 ? (sum_pos_err / static_cast<double>(count_pos)) : 0.0;
  m.mean_ee_rot_err_deg = count_rot > 0 ? (sum_rot_deg / static_cast<double>(count_rot)) : 0.0;
  m.solve_seconds = solve_seconds;
  m.fps_throughput = solve_seconds > 1e-12 ? (static_cast<double>(T) / solve_seconds) : 0.0;
  return m;
}

IkResult solve_stage1_ik(const RobotSpec& robot,
                         const CalibratedReference& ref,
                         const IkOptions& opts) {
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = ref.q_human.size();
  const int nv = robot.model.nv;
  const int nj = nv - 6;
  const double dt = 1.0 / std::max(ref.fps, 1e-6);

  IkResult out;
  out.q_pin.resize(T);
  out.q_htmr.resize(static_cast<Eigen::Index>(T), robot.model.nq);
  if (T == 0) return out;

  pinocchio::Data data(robot.model);
  elastiqp::das::Solver qp_solver;
  qp_solver.settings.eps_abs = 1e-7;
  qp_solver.settings.max_iter = 500;
  qp_solver.settings.ruiz = true;

  // Initialize frame 0 at calibrated root pose + natural standing joint angles
  const Eigen::VectorXd qj_nom = robot.neutral_standing_q().tail(nj);
  const pinocchio::FrameIndex waist_frame = robot.require_frame(robot.keyframes.waist);
  Eigen::VectorXd q_prev = robot.neutral_standing_q();
  q_prev.head<3>() = ref.q_human[0].root_pos;
  const auto& rq0 = ref.q_human[0].root_quat;
  q_prev[3] = rq0.x();
  q_prev[4] = rq0.y();
  q_prev[5] = rq0.z();
  q_prev[6] = rq0.w();

  // Inequality constraint buffer: 2 * nj rows for combined box & step-velocity limits
  Eigen::MatrixXd G = Eigen::MatrixXd::Zero(2 * nj, nv);
  for (int j = 0; j < nj; ++j) {
    G(j, 6 + j) = 1.0;        // dq_j <= hi_j
    G(nj + j, 6 + j) = -1.0;  // -dq_j <= -lo_j  <=> dq_j >= lo_j
  }
  Eigen::VectorXd h(2 * nj);
  const Eigen::VectorXd hard_pen =
      Eigen::VectorXd::Constant(2 * nj, std::numeric_limits<double>::infinity());
  const Eigen::MatrixXd A_empty(0, nv);
  const Eigen::VectorXd b_empty(0);

  auto eval_cost = [&](const Eigen::VectorXd& q, std::size_t k,
                       const Eigen::VectorXd& qj_anchor, bool apply_prev_reg) {
    pinocchio::forwardKinematics(robot.model, data, q);
    pinocchio::updateFramePlacements(robot.model, data);
    double cost = 0.0;
    for (const auto& kt : ref.targets) {
      const auto& oMf = data.oMf[kt.robot_frame];
      const Eigen::Vector3d dp = oMf.translation() - kt.positions[k];
      cost += opts.w_pos * dp.squaredNorm();
      if (kt.track_orientation) {
        const Eigen::Vector3d dR =
            pinocchio::log3(kt.rotations[k].transpose() * oMf.rotation());
        cost += opts.w_rot * dR.squaredNorm();
      }
    }
    if (opts.w_pelvis_rot > 0.0 && k < ref.q_human.size()) {
      const Eigen::Matrix3d R_pelvis_ref = ref.q_human[k].root_quat.toRotationMatrix();
      const Eigen::Vector3d dR_p =
          pinocchio::log3(R_pelvis_ref.transpose() * data.oMf[waist_frame].rotation());
      cost += opts.w_pelvis_rot * dR_p.squaredNorm();
    }
    if (apply_prev_reg) {
      cost += opts.w_joint_reg * (q.tail(nj) - qj_anchor).squaredNorm();
      cost += opts.w_posture_reg * (q.tail(nj) - qj_nom).squaredNorm();
    }
    return cost;
  };

  Eigen::Matrix<double, 6, Eigen::Dynamic> J6(6, nv);

  for (std::size_t k = 0; k < T; ++k) {
    Eigen::VectorXd q = q_prev;
    if (k == 0) {
      q.head<3>() = ref.q_human[0].root_pos;
    }
    const Eigen::VectorXd qj_prev = q_prev.tail(nj);
    const int max_iters = (k == 0) ? opts.max_iters_first_frame : opts.max_iters_per_frame;
    const bool use_vel_bounds = (k > 0);

    // Precompute allowed joint range [lo_abs, hi_abs] for frame k (Eq. 8)
    Eigen::VectorXd qj_lo = robot.q_lower;
    Eigen::VectorXd qj_hi = robot.q_upper;
    if (use_vel_bounds) {
      for (int j = 0; j < nj; ++j) {
        qj_lo[j] = std::max(qj_lo[j], qj_prev[j] - robot.v_limit[j] * dt);
        qj_hi[j] = std::min(qj_hi[j], qj_prev[j] + robot.v_limit[j] * dt);
        if (qj_lo[j] > qj_hi[j]) {
          const double mid = 0.5 * (qj_lo[j] + qj_hi[j]);
          qj_lo[j] = qj_hi[j] = mid;
        }
      }
      // Project initial joint state into feasible box
      for (int j = 0; j < nj; ++j) {
        q[7 + j] = std::clamp(q[7 + j], qj_lo[j], qj_hi[j]);
      }
    }

    double cur_cost = eval_cost(q, k, qj_prev, true);

    for (int it = 0; it < max_iters; ++it) {
      pinocchio::computeJointJacobians(robot.model, data, q);
      pinocchio::updateFramePlacements(robot.model, data);

      Eigen::MatrixXd H = Eigen::MatrixXd::Identity(nv, nv) * opts.base_damping;
      Eigen::VectorXd g = Eigen::VectorXd::Zero(nv);

      for (const auto& kt : ref.targets) {
        const auto& oMf = data.oMf[kt.robot_frame];
        J6.setZero();
        pinocchio::getFrameJacobian(
            robot.model, data, kt.robot_frame, pinocchio::LOCAL_WORLD_ALIGNED, J6);

        // Position residual: p(q + dq) ~= p(q) + J_lwa_v * dq - p_ref
        const Eigen::Vector3d res_p = oMf.translation() - kt.positions[k];
        const auto Jp = J6.topRows<3>();
        H.noalias() += (2.0 * opts.w_pos) * (Jp.transpose() * Jp);
        g.noalias() += (2.0 * opts.w_pos) * (Jp.transpose() * res_p);

        if (kt.track_orientation) {
          // Orientation residual in world-aligned tangent: log3(R_ref * R^T)
          // With LOCAL_WORLD_ALIGNED angular Jacobian Jw, R^+ = exp(Jw * dq) * R
          const Eigen::Vector3d err_w =
              pinocchio::log3(oMf.rotation() * kt.rotations[k].transpose());
          const auto Jw = J6.bottomRows<3>();
          H.noalias() += (2.0 * opts.w_rot) * (Jw.transpose() * Jw);
          g.noalias() += (2.0 * opts.w_rot) * (Jw.transpose() * err_w);
        }
      }

      if (opts.w_pelvis_rot > 0.0 && k < ref.q_human.size()) {
        J6.setZero();
        pinocchio::getFrameJacobian(
            robot.model, data, waist_frame, pinocchio::LOCAL_WORLD_ALIGNED, J6);
        const Eigen::Matrix3d R_pelvis_ref = ref.q_human[k].root_quat.toRotationMatrix();
        const Eigen::Vector3d err_p =
            pinocchio::log3(data.oMf[waist_frame].rotation() * R_pelvis_ref.transpose());
        const auto Jw = J6.bottomRows<3>();
        H.noalias() += (2.0 * opts.w_pelvis_rot) * (Jw.transpose() * Jw);
        g.noalias() += (2.0 * opts.w_pelvis_rot) * (Jw.transpose() * err_p);
      }

      // Joint proximity & natural posture regularization
      const Eigen::VectorXd dq_reg = q.tail(nj) - qj_prev;
      const Eigen::VectorXd dq_nom = q.tail(nj) - qj_nom;
      H.diagonal().tail(nj).array() += 2.0 * (opts.w_joint_reg + opts.w_posture_reg);
      g.tail(nj).noalias() += (2.0 * opts.w_joint_reg) * dq_reg + (2.0 * opts.w_posture_reg) * dq_nom;

      for (int j = 0; j < nj; ++j) {
        h[j] = qj_hi[j] - q[7 + j];
        h[nj + j] = q[7 + j] - qj_lo[j];
      }

      qp_solver.setup(H, g, A_empty, b_empty, G, h, hard_pen);
      const auto& sol = qp_solver.solve();
      const Eigen::VectorXd dv = sol.x;
      if (dv.lpNorm<Eigen::Infinity>() <= opts.step_tol) {
        break;
      }

      // Backtracking Armijo / merit line search inside the convex joint box
      double alpha = 1.0;
      const double dir_deriv = g.dot(dv);
      Eigen::VectorXd q_cand = q;
      bool accepted = false;
      for (int ls = 0; ls < 8; ++ls) {
        q_cand = pinocchio::integrate(robot.model, q, alpha * dv);
        for (int j = 0; j < nj; ++j) {
          q_cand[7 + j] = std::clamp(q_cand[7 + j], qj_lo[j], qj_hi[j]);
        }
        const double cand_cost = eval_cost(q_cand, k, qj_prev, true);
        if (cand_cost <= cur_cost + 1e-4 * alpha * std::min(dir_deriv, 0.0) || cand_cost < cur_cost) {
          q = q_cand;
          cur_cost = cand_cost;
          accepted = true;
          break;
        }
        alpha *= 0.5;
      }
      if (!accepted) {
        q = pinocchio::integrate(robot.model, q, 0.1 * dv);
        for (int j = 0; j < nj; ++j) {
          q[7 + j] = std::clamp(q[7 + j], qj_lo[j], qj_hi[j]);
        }
        break;
      }
    }

    out.q_pin[k] = q;
    out.q_htmr.row(static_cast<Eigen::Index>(k)) = robot.to_htmr_q(q).transpose();
    q_prev = q;
  }

  const double secs =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  out.metrics = evaluate_kinematic_tracking(robot, ref, out.q_pin, secs);
  return out;
}

}  // namespace htmr::spark
