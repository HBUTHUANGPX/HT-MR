#include <algorithm>
#include <cmath>
#include <limits>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <vector>

#include "spark/contracts/constants.hpp"
#include "spark/core/kdto.hpp"
#include "spark/core/kto.hpp"
#include "spark/math/cwc.hpp"

namespace htmr::spark {

KtoMetrics evaluate_kto_metrics(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_pin,
                                const std::vector<Eigen::VectorXd>& v,
                                const FootContactSchedule& contacts, double fps,
                                double solve_seconds) {
  KtoMetrics m;
  m.solve_seconds = solve_seconds;
  const std::size_t T = q_pin.size();
  if (T == 0) return m;

  const double dt = 1.0 / std::max(fps, kMinFpsFloor);
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  pinocchio::Data data(robot.model);
  m.min_foot_z_m = std::numeric_limits<double>::infinity();
  m.min_collision_margin_m = std::numeric_limits<double>::infinity();

  for (std::size_t k = 0; k < T; ++k) {
    const auto& qk = q_pin[k];
    const auto& vk = v[k];
    if (k + 1 < T) {
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, v[k + 1] * dt);
      const Eigen::VectorXd def = pinocchio::difference(robot.model, qpred, q_pin[k + 1]);
      m.max_kin_defect = std::max(m.max_kin_defect, def.lpNorm<Eigen::Infinity>());
    }

    for (int j = 0; j < nj; ++j) {
      const double qj = qk[kFloatingBaseConfigDim + j];
      m.max_pos_limit_violation =
          std::max({m.max_pos_limit_violation, robot.q_lower[j] - qj, qj - robot.q_upper[j]});
      m.max_vel_limit_violation = std::max(
          m.max_vel_limit_violation, std::abs(vk[kFloatingBaseTangentDim + j]) - robot.v_limit[j]);
    }

    pinocchio::forwardKinematics(robot.model, data, qk, vk);
    pinocchio::updateFramePlacements(robot.model, data);

    auto check_foot = [&](ContactPhase phase, pinocchio::FrameIndex sf) {
      const auto& oMf = data.oMf[sf];
      m.min_foot_z_m = std::min(m.min_foot_z_m, oMf.translation().z());
      if (phase == ContactPhase::FirstContact) {
        const double cos_t = std::clamp(oMf.rotation()(2, 2), -1.0, 1.0);
        m.max_first_contact_tilt_deg =
            std::max(m.max_first_contact_tilt_deg, std::acos(cos_t) * (180.0 / M_PI));
      } else if (phase == ContactPhase::Stance) {
        const auto nu = pinocchio::getFrameVelocity(robot.model, data, sf, pinocchio::LOCAL);
        m.max_stance_vel_mps = std::max(m.max_stance_vel_mps, nu.linear().head<2>().norm());
        m.max_stance_omega_rps = std::max(m.max_stance_omega_rps, nu.angular().norm());
      }
    };
    check_foot(contacts.left[k], robot.left_sole_frame);
    check_foot(contacts.right[k], robot.right_sole_frame);

    for (const auto& cp : robot.collision_pairs) {
      const double dist =
          (data.oMf[cp.frame_a].translation() - data.oMf[cp.frame_b].translation()).norm();
      m.min_collision_margin_m = std::min(m.min_collision_margin_m, dist - cp.min_distance);
    }
  }
  if (!std::isfinite(m.min_collision_margin_m)) m.min_collision_margin_m = 0.0;
  return m;
}

KdtoMetrics evaluate_kdto_metrics(const RobotSpec& robot, const KdtoTrajectory& traj,
                                  const FootContactSchedule& contacts, double solve_seconds) {
  KdtoMetrics m;
  m.solve_seconds = solve_seconds;
  const std::size_t T = traj.q_pin.size();
  if (T == 0) return m;

  const double dt = 1.0 / std::max(traj.fps, kMinFpsFloor);
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  pinocchio::Data data(robot.model);
  m.min_foot_z_m = std::numeric_limits<double>::infinity();
  m.min_collision_margin_m = std::numeric_limits<double>::infinity();

  const auto C_left = build_cwc_matrix(robot.left_foot_box.half_length_x,
                                       robot.left_foot_box.half_width_y, robot.friction_mu);
  const auto C_right = build_cwc_matrix(robot.right_foot_box.half_length_x,
                                        robot.right_foot_box.half_width_y, robot.friction_mu);
  const pinocchio::JointIndex jid_l = robot.model.frames[robot.left_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_l = robot.model.frames[robot.left_sole_frame].placement;
  const pinocchio::JointIndex jid_r = robot.model.frames[robot.right_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_r = robot.model.frames[robot.right_sole_frame].placement;
  std::vector<pinocchio::Force> fext(static_cast<std::size_t>(robot.model.njoints),
                                     pinocchio::Force::Zero());

  for (std::size_t k = 0; k < T; ++k) {
    const auto& qk = traj.q_pin[k];
    const auto& vk = traj.v[k];
    const auto& ak = traj.a[k];
    const auto& tk = traj.tau_j[k];
    const auto& wl = traj.w_l[k];
    const auto& wr = traj.w_r[k];

    if (k + 1 < T) {
      const Eigen::VectorXd dv = traj.v[k + 1] - vk - dt * ak;
      m.max_vel_defect = std::max(m.max_vel_defect, dv.lpNorm<Eigen::Infinity>());
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, traj.v[k + 1] * dt);
      const Eigen::VectorXd dq = pinocchio::difference(robot.model, qpred, traj.q_pin[k + 1]);
      m.max_kin_defect = std::max(m.max_kin_defect, dq.lpNorm<Eigen::Infinity>());
    }

    for (int j = 0; j < nj; ++j) {
      const double qj = qk[kFloatingBaseConfigDim + j];
      m.max_pos_limit_violation =
          std::max({m.max_pos_limit_violation, robot.q_lower[j] - qj, qj - robot.q_upper[j]});
      m.max_vel_limit_violation = std::max(
          m.max_vel_limit_violation, std::abs(vk[kFloatingBaseTangentDim + j]) - robot.v_limit[j]);
      const double tj = std::abs(tk[j]);
      m.max_torque_violation = std::max(m.max_torque_violation, tj - robot.tau_limit[j]);
      if (robot.tau_limit[j] > 1e-6) {
        m.max_torque_ratio = std::max(m.max_torque_ratio, tj / robot.tau_limit[j]);
      }
    }

    fext[jid_l].setZero();
    fext[jid_r].setZero();
    if (contacts.left[k] != ContactPhase::Swing) {
      fext[jid_l] += jMs_l.act(pinocchio::Force(wl));
      m.max_cwc_violation = std::max(m.max_cwc_violation, max_cwc_violation(wl, C_left));
    } else {
      m.max_swing_wrench = std::max(m.max_swing_wrench, wl.lpNorm<Eigen::Infinity>());
    }
    if (contacts.right[k] != ContactPhase::Swing) {
      fext[jid_r] += jMs_r.act(pinocchio::Force(wr));
      m.max_cwc_violation = std::max(m.max_cwc_violation, max_cwc_violation(wr, C_right));
    } else {
      m.max_swing_wrench = std::max(m.max_swing_wrench, wr.lpNorm<Eigen::Infinity>());
    }

    Eigen::VectorXd eom = pinocchio::rnea(robot.model, data, qk, vk, ak, fext);
    eom.tail(nj) -= tk;
    m.max_eom_residual = std::max(m.max_eom_residual, eom.lpNorm<Eigen::Infinity>());

    pinocchio::forwardKinematics(robot.model, data, qk, vk);
    pinocchio::updateFramePlacements(robot.model, data);

    auto check_foot = [&](ContactPhase phase, pinocchio::FrameIndex sf) {
      const auto& oMf = data.oMf[sf];
      m.min_foot_z_m = std::min(m.min_foot_z_m, oMf.translation().z());
      if (phase == ContactPhase::Stance) {
        const auto nu = pinocchio::getFrameVelocity(robot.model, data, sf, pinocchio::LOCAL);
        m.max_stance_slip_mps = std::max(m.max_stance_slip_mps, nu.linear().head<2>().norm());
        m.max_stance_omega_rps = std::max(m.max_stance_omega_rps, nu.angular().norm());
      }
    };
    check_foot(contacts.left[k], robot.left_sole_frame);
    check_foot(contacts.right[k], robot.right_sole_frame);

    for (const auto& cp : robot.collision_pairs) {
      const double dist =
          (data.oMf[cp.frame_a].translation() - data.oMf[cp.frame_b].translation()).norm();
      m.min_collision_margin_m = std::min(m.min_collision_margin_m, dist - cp.min_distance);
    }
  }
  if (!std::isfinite(m.min_collision_margin_m)) m.min_collision_margin_m = 0.0;
  return m;
}

}  // namespace htmr::spark
