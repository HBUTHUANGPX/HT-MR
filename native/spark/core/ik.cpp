#include "spark/core/ik.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <elastiqp/elastiqp.hpp>
#include <limits>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/spatial.hpp>

namespace htmr::spark {

IkMetrics evaluate_kinematic_tracking(const RobotSpec& robot, const CalibratedReference& ref,
                                      const std::vector<Eigen::VectorXd>& q_pin,
                                      double solve_seconds) {
  IkMetrics m;
  const std::size_t T = q_pin.size();
  if (T == 0) return m;
  const int nj = robot.model.nv - kFloatingBaseTangentDim;
  const double dt = 1.0 / std::max(ref.fps, kMinFpsFloor);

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
        const Eigen::Vector3d rerr = pinocchio::log3(oMf.rotation().transpose() * kt.rotations[k]);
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

IkResult solve_stage1_ik(const RobotSpec& robot, const CalibratedReference& ref,
                         const IkOptions& opts, StageObserver* observer) {
  opts.validate();
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = ref.q_human.size();
  if (observer) observer->on_stage_begin("ik", T);

  const int nq = robot.model.nq;
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  const double dt = 1.0 / std::max(ref.fps, kMinFpsFloor);

  IkResult out;
  out.q_pin.resize(T);
  out.q_htmr.resize(static_cast<Eigen::Index>(T), nq);
  if (T == 0) {
    if (observer) observer->on_stage_end("ik", 0.0);
    return out;
  }

  pinocchio::Data data(robot.model);
  elastiqp::das::Solver qp_solver;
  qp_solver.settings.eps_abs = opts.qp_eps_abs;
  qp_solver.settings.max_iter = opts.qp_max_iter;
  qp_solver.settings.ruiz = true;

  // Preallocate all workspace buffers once outside the frame/SQP loop (Rule 5: zero hot-path
  // mallocs)
  const Eigen::VectorXd qj_nom = robot.neutral_standing_q().tail(nj);
  const pinocchio::FrameIndex waist_frame = robot.keyframe_ids.waist;
  Eigen::VectorXd q_prev = robot.neutral_standing_q();
  q_prev.head<kBaseTranslationDim>() = ref.q_human[0].root_pos;
  const auto& rq0 = ref.q_human[0].root_quat;
  q_prev[kPinQuatXIdx] = rq0.x();
  q_prev[kPinQuatYIdx] = rq0.y();
  q_prev[kPinQuatZIdx] = rq0.z();
  q_prev[kPinQuatWIdx] = rq0.w();

  const Eigen::Index two_nj = 2 * static_cast<Eigen::Index>(nj);
  Eigen::MatrixXd G = Eigen::MatrixXd::Zero(two_nj, nv);
  for (int j = 0; j < nj; ++j) {
    G(j, kFloatingBaseTangentDim + j) = 1.0;
    G(nj + j, kFloatingBaseTangentDim + j) = -1.0;
  }
  Eigen::VectorXd h(two_nj);
  const Eigen::VectorXd hard_pen =
      Eigen::VectorXd::Constant(two_nj, std::numeric_limits<double>::infinity());
  const Eigen::MatrixXd A_empty(0, nv);
  const Eigen::VectorXd b_empty(0);

  Eigen::VectorXd q(nq);
  Eigen::VectorXd q_cand(nq);
  Eigen::VectorXd qj_prev(nj);
  Eigen::VectorXd qj_lo(nj);
  Eigen::VectorXd qj_hi(nj);
  Eigen::VectorXd dq_reg(nj);
  Eigen::VectorXd dq_nom(nj);
  Eigen::VectorXd step_v(nv);
  Eigen::MatrixXd H(nv, nv);
  Eigen::VectorXd g(nv);
  Eigen::Matrix<double, kFloatingBaseTangentDim, Eigen::Dynamic> J6(kFloatingBaseTangentDim, nv);

  auto eval_cost = [&](const Eigen::VectorXd& q_eval, std::size_t k,
                       const Eigen::VectorXd& qj_anchor) {
    pinocchio::forwardKinematics(robot.model, data, q_eval);
    pinocchio::updateFramePlacements(robot.model, data);
    double cost = 0.0;
    for (const auto& kt : ref.targets) {
      const auto& oMf = data.oMf[kt.robot_frame];
      const Eigen::Vector3d dp = oMf.translation() - kt.positions[k];
      cost += opts.w_pos * dp.squaredNorm();
      if (kt.track_orientation) {
        const Eigen::Vector3d dR = pinocchio::log3(kt.rotations[k].transpose() * oMf.rotation());
        cost += opts.w_rot * dR.squaredNorm();
      }
    }
    if (opts.w_pelvis_rot > 0.0 && k < ref.q_human.size()) {
      const Eigen::Vector3d dR_p =
          pinocchio::log3(ref.q_human[k].root_rot.transpose() * data.oMf[waist_frame].rotation());
      cost += opts.w_pelvis_rot * dR_p.squaredNorm();
    }
    cost += opts.w_joint_reg * (q_eval.tail(nj) - qj_anchor).squaredNorm();
    cost += opts.w_posture_reg * (q_eval.tail(nj) - qj_nom).squaredNorm();
    return cost;
  };

  for (std::size_t k = 0; k < T; ++k) {
    q = q_prev;
    if (k == 0) {
      q.head<kBaseTranslationDim>() = ref.q_human[0].root_pos;
    }
    qj_prev = q_prev.tail(nj);
    const int max_iters = (k == 0) ? opts.max_iters_first_frame : opts.max_iters_per_frame;
    const bool use_vel_bounds = (k > 0);

    qj_lo = robot.q_lower;
    qj_hi = robot.q_upper;
    if (use_vel_bounds) {
      for (int j = 0; j < nj; ++j) {
        qj_lo[j] = std::max(qj_lo[j], qj_prev[j] - robot.v_limit[j] * dt);
        qj_hi[j] = std::min(qj_hi[j], qj_prev[j] + robot.v_limit[j] * dt);
        if (qj_lo[j] > qj_hi[j]) {
          const double mid = 0.5 * (qj_lo[j] + qj_hi[j]);
          qj_lo[j] = qj_hi[j] = mid;
        }
      }
      for (int j = 0; j < nj; ++j) {
        q[kFloatingBaseConfigDim + j] =
            std::clamp(q[kFloatingBaseConfigDim + j], qj_lo[j], qj_hi[j]);
      }
    }

    double cur_cost = eval_cost(q, k, qj_prev);

    for (int it = 0; it < max_iters; ++it) {
      pinocchio::computeJointJacobians(robot.model, data, q);
      pinocchio::updateFramePlacements(robot.model, data);

      H.setZero();
      H.diagonal().setConstant(opts.base_damping);
      g.setZero();

      for (const auto& kt : ref.targets) {
        const auto& oMf = data.oMf[kt.robot_frame];
        J6.setZero();
        pinocchio::getFrameJacobian(robot.model, data, kt.robot_frame,
                                    pinocchio::LOCAL_WORLD_ALIGNED, J6);

        const Eigen::Vector3d res_p = oMf.translation() - kt.positions[k];
        const auto Jp = J6.topRows<3>();
        H.noalias() += (2.0 * opts.w_pos) * (Jp.transpose() * Jp);
        g.noalias() += (2.0 * opts.w_pos) * (Jp.transpose() * res_p);

        if (kt.track_orientation) {
          const Eigen::Vector3d err_w =
              pinocchio::log3(oMf.rotation() * kt.rotations[k].transpose());
          const auto Jw = J6.bottomRows<3>();
          H.noalias() += (2.0 * opts.w_rot) * (Jw.transpose() * Jw);
          g.noalias() += (2.0 * opts.w_rot) * (Jw.transpose() * err_w);
        }
      }

      if (opts.w_pelvis_rot > 0.0 && k < ref.q_human.size()) {
        J6.setZero();
        pinocchio::getFrameJacobian(robot.model, data, waist_frame, pinocchio::LOCAL_WORLD_ALIGNED,
                                    J6);
        const Eigen::Vector3d err_p =
            pinocchio::log3(data.oMf[waist_frame].rotation() * ref.q_human[k].root_rot.transpose());
        const auto Jw = J6.bottomRows<3>();
        H.noalias() += (2.0 * opts.w_pelvis_rot) * (Jw.transpose() * Jw);
        g.noalias() += (2.0 * opts.w_pelvis_rot) * (Jw.transpose() * err_p);
      }

      dq_reg = q.tail(nj) - qj_prev;
      dq_nom = q.tail(nj) - qj_nom;
      H.diagonal().tail(nj).array() += 2.0 * (opts.w_joint_reg + opts.w_posture_reg);
      g.tail(nj).noalias() +=
          (2.0 * opts.w_joint_reg) * dq_reg + (2.0 * opts.w_posture_reg) * dq_nom;

      for (int j = 0; j < nj; ++j) {
        h[j] = qj_hi[j] - q[kFloatingBaseConfigDim + j];
        h[nj + j] = q[kFloatingBaseConfigDim + j] - qj_lo[j];
      }

      qp_solver.setup(H, g, A_empty, b_empty, G, h, hard_pen);
      const auto& sol = qp_solver.solve();
      if (sol.x.lpNorm<Eigen::Infinity>() <= opts.step_tol) {
        break;
      }

      double alpha = 1.0;
      const double dir_deriv = g.dot(sol.x);
      bool accepted = false;
      for (int ls = 0; ls < opts.line_search_max_steps; ++ls) {
        step_v.noalias() = alpha * sol.x;
        pinocchio::integrate(robot.model, q, step_v, q_cand);
        for (int j = 0; j < nj; ++j) {
          q_cand[kFloatingBaseConfigDim + j] =
              std::clamp(q_cand[kFloatingBaseConfigDim + j], qj_lo[j], qj_hi[j]);
        }
        const double cand_cost = eval_cost(q_cand, k, qj_prev);
        if (cand_cost <= cur_cost + opts.armijo_c1 * alpha * std::min(dir_deriv, 0.0) ||
            cand_cost < cur_cost) {
          q = q_cand;
          cur_cost = cand_cost;
          accepted = true;
          break;
        }
        alpha *= 0.5;
      }
      if (!accepted) {
        step_v.noalias() = opts.fallback_step_scale * sol.x;
        pinocchio::integrate(robot.model, q, step_v, q_cand);
        q = q_cand;
        for (int j = 0; j < nj; ++j) {
          q[kFloatingBaseConfigDim + j] =
              std::clamp(q[kFloatingBaseConfigDim + j], qj_lo[j], qj_hi[j]);
        }
        break;
      }
    }

    out.q_pin[k] = q;
    robot.write_htmr_q_row(q, out.q_htmr, static_cast<Eigen::Index>(k));
    q_prev = q;
  }

  const double secs =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  out.metrics = evaluate_kinematic_tracking(robot, ref, out.q_pin, secs);
  if (observer) observer->on_stage_end("ik", secs);
  return out;
}

}  // namespace htmr::spark
