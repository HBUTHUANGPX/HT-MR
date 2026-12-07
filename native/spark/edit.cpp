#include "edit.hpp"
#include <Eigen/Cholesky>
#include <pinocchio/spatial.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace htmr::spark {
namespace {

double compute_com_z(const RobotSpec& robot, pinocchio::Data& data, const Eigen::VectorXd& q) {
  return pinocchio::centerOfMass(robot.model, data, q, false).z();
}

double compute_max_com_z(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& qs) {
  pinocchio::Data data(robot.model);
  double zmax = -1e9;
  for (const auto& q : qs) {
    zmax = std::max(zmax, compute_com_z(robot, data, q));
  }
  return zmax;
}

// Build a natural upright standing pose whose feet sit on the exact ground footprint of q_anchor.
Eigen::VectorXd make_aligned_standing_q(const RobotSpec& robot, const Eigen::VectorXd& q_anchor) {
  pinocchio::Data data(robot.model);
  pinocchio::forwardKinematics(robot.model, data, q_anchor);
  pinocchio::updateFramePlacements(robot.model, data);
  const Eigen::Vector3d pL_anc = data.oMf[robot.left_sole_frame].translation();
  const Eigen::Vector3d pR_anc = data.oMf[robot.right_sole_frame].translation();
  const Eigen::Matrix3d RL_anc = data.oMf[robot.left_sole_frame].rotation();
  const Eigen::Matrix3d RR_anc = data.oMf[robot.right_sole_frame].rotation();

  Eigen::VectorXd q_stand = robot.neutral_standing_q();
  const Eigen::Quaterniond qa(q_anchor[6], q_anchor[3], q_anchor[4], q_anchor[5]);
  const Eigen::Matrix3d Ra = qa.normalized().toRotationMatrix();
  const double yaw = std::atan2(Ra(1, 0), Ra(0, 0));
  const Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

  q_stand[0] = 0.5 * (pL_anc.x() + pR_anc.x());
  q_stand[1] = 0.5 * (pL_anc.y() + pR_anc.y());
  q_stand[3] = q_yaw.x();
  q_stand[4] = q_yaw.y();
  q_stand[5] = q_yaw.z();
  q_stand[6] = q_yaw.w();

  pinocchio::forwardKinematics(robot.model, data, q_stand);
  pinocchio::updateFramePlacements(robot.model, data);
  const double sole_z = 0.5 * (data.oMf[robot.left_sole_frame].translation().z() +
                               data.oMf[robot.right_sole_frame].translation().z());
  q_stand[2] -= sole_z;

  // Match horizontal foot stance (pL_xy, pR_xy, flat yaw) cleanly via damped Gauss-Newton
  auto flat_yaw_rot = [](const Eigen::Matrix3d& R) {
    const double fy = std::atan2(R(1, 0), R(0, 0));
    return Eigen::AngleAxisd(fy, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  };
  const Eigen::Vector3d target_pL(pL_anc.x(), pL_anc.y(), 0.0);
  const Eigen::Vector3d target_pR(pR_anc.x(), pR_anc.y(), 0.0);
  const Eigen::Matrix3d target_RL = flat_yaw_rot(RL_anc);
  const Eigen::Matrix3d target_RR = flat_yaw_rot(RR_anc);
  const Eigen::VectorXd q_nom = q_stand;
  const int nv = robot.model.nv;
  const int nj = nv - 6;
  Eigen::MatrixXd JL(6, nv), JR(6, nv);

  for (int it = 0; it < 15; ++it) {
    pinocchio::computeJointJacobians(robot.model, data, q_stand);
    pinocchio::updateFramePlacements(robot.model, data);
    JL.setZero();
    JR.setZero();
    pinocchio::getFrameJacobian(
        robot.model, data, robot.left_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED, JL);
    pinocchio::getFrameJacobian(
        robot.model, data, robot.right_sole_frame, pinocchio::LOCAL_WORLD_ALIGNED, JR);

    Eigen::MatrixXd H = 0.05 * Eigen::MatrixXd::Identity(nv, nv);
    Eigen::VectorXd g = 0.05 * pinocchio::difference(robot.model, q_nom, q_stand);
    // Keep upper body & pelvis upright near q_nom
    H.diagonal().segment<3>(3).array() += 5.0;

    auto add_foot_task = [&](pinocchio::FrameIndex sf, const Eigen::MatrixXd& J,
                             const Eigen::Vector3d& tp, const Eigen::Matrix3d& tR) {
      const auto& oMf = data.oMf[sf];
      Eigen::Matrix<double, 6, 1> err;
      err.head<3>() = oMf.translation() - tp;
      err.tail<3>() = pinocchio::log3(oMf.rotation() * tR.transpose());
      H.noalias() += 50.0 * (J.transpose() * J);
      g.noalias() += 50.0 * (J.transpose() * err);
    };
    add_foot_task(robot.left_sole_frame, JL, target_pL, target_RL);
    add_foot_task(robot.right_sole_frame, JR, target_pR, target_RR);

    const Eigen::VectorXd dv = -H.ldlt().solve(g);
    q_stand = pinocchio::integrate(robot.model, q_stand, 0.8 * dv);
    for (int j = 0; j < nj; ++j) {
      q_stand[7 + j] = std::clamp(q_stand[7 + j], robot.q_lower[j], robot.q_upper[j]);
    }
    if (dv.lpNorm<Eigen::Infinity>() < 1e-5) break;
  }
  return q_stand;
}

double min_jerk_alpha(double s) {
  s = std::clamp(s, 0.0, 1.0);
  return s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
}

}  // namespace

JumpHigherResult edit_jump_higher(const RobotSpec& robot,
                                  const std::vector<Eigen::VectorXd>& q_ik,
                                  const FootContactSchedule& contacts,
                                  double fps,
                                  double height_scale,
                                  const KtoOptions& kto_opts,
                                  const IdQpOptions& id_opts,
                                  const KdtoOptions& kdto_opts) {
  if (q_ik.size() < 6) {
    throw std::invalid_argument("edit_jump_higher requires at least 6 frames");
  }
  JumpHigherResult res;
  res.scale_requested = height_scale;

  const std::size_t T = q_ik.size();
  // Locate the longest contiguous double-swing flight window (or synthesize aerial boost around apex)
  std::size_t best_s = 0, best_len = 0;
  std::size_t cur_s = 0, cur_len = 0;
  for (std::size_t k = 0; k < T; ++k) {
    const bool aerial =
        (contacts.left[k] == ContactPhase::Swing && contacts.right[k] == ContactPhase::Swing);
    if (aerial) {
      if (cur_len == 0) cur_s = k;
      ++cur_len;
      if (cur_len > best_len) {
        best_len = cur_len;
        best_s = cur_s;
      }
    } else {
      cur_len = 0;
    }
  }

  pinocchio::Data data(robot.model);
  std::vector<double> com_z(T, 0.0);
  for (std::size_t k = 0; k < T; ++k) {
    com_z[k] = compute_com_z(robot, data, q_ik[k]);
  }
  res.orig_apex_com_z = *std::max_element(com_z.begin(), com_z.end());

  // Fallback if clip has <2 detected double-swing frames: create flight window around max CoM z
  FootContactSchedule base_contacts = contacts;
  if (best_len < 2) {
    const auto apex_it = std::max_element(com_z.begin(), com_z.end());
    const std::size_t apex_k = static_cast<std::size_t>(std::distance(com_z.begin(), apex_it));
    best_s = apex_k > 4 ? apex_k - 4 : 1;
    const std::size_t best_e = std::min(T - 2, apex_k + 4);
    best_len = best_e >= best_s ? (best_e - best_s + 1) : 2;
    for (std::size_t k = best_s; k < best_s + best_len; ++k) {
      base_contacts.left[k] = ContactPhase::Swing;
      base_contacts.right[k] = ContactPhase::Swing;
    }
    if (best_s + best_len < T) {
      base_contacts.left[best_s + best_len] = ContactPhase::FirstContact;
      base_contacts.right[best_s + best_len] = ContactPhase::FirstContact;
    }
  }

  const std::size_t k_to = best_s;
  const std::size_t k_td = best_s + best_len - 1;
  res.orig_flight_frames = best_len;

  const double z_to = com_z[k_to > 0 ? k_to - 1 : k_to];
  const double z_td = com_z[k_td + 1 < T ? k_td + 1 : k_td];
  const double z_base_ref = 0.5 * (z_to + z_td);
  const double orig_excursion = std::max(0.03, res.orig_apex_com_z - z_base_ref);

  // Scale vertical trajectory in [k_to, k_td] with smooth parabolic / excursion amplification
  std::vector<Eigen::VectorXd> q_flight_scaled(best_len);
  double new_apex_com = -1e9;
  for (std::size_t i = 0; i < best_len; ++i) {
    const std::size_t k = k_to + i;
    const double u = best_len > 1 ? static_cast<double>(i) / static_cast<double>(best_len - 1) : 0.5;
    // Smooth sine arch + CoM excursion scaling so boundary positions match takeoff/landing cleanly
    const double arch = std::sin(M_PI * u);
    const double dz_extra = (height_scale - 1.0) * orig_excursion * arch;
    q_flight_scaled[i] = q_ik[k];
    q_flight_scaled[i][2] += dz_extra;
    new_apex_com = std::max(new_apex_com, compute_com_z(robot, data, q_flight_scaled[i]));
  }
  res.edited_ref_apex_com_z = std::max(res.orig_apex_com_z, new_apex_com);
  res.com_excursion_ratio =
      std::max(1.0, (res.edited_ref_apex_com_z - z_base_ref) / orig_excursion);

  // SPARK Sec. V-B: Resample flight phase to sqrt(alpha_CoM) * L_orig frames at fixed dt!
  const std::size_t new_len = std::max<std::size_t>(
      best_len + 1,
      static_cast<std::size_t>(std::llround(std::sqrt(res.com_excursion_ratio) *
                                            static_cast<double>(best_len))));
  res.resampled_flight_frames = new_len;

  std::vector<Eigen::VectorXd> q_flight_resampled(new_len);
  for (std::size_t j = 0; j < new_len; ++j) {
    const double s =
        (new_len > 1)
            ? (static_cast<double>(j) * static_cast<double>(best_len - 1)) /
                  static_cast<double>(new_len - 1)
            : 0.0;
    const std::size_t i0 = std::min(best_len - 1, static_cast<std::size_t>(std::floor(s)));
    const std::size_t i1 = std::min(best_len - 1, i0 + 1);
    const double alpha = s - static_cast<double>(i0);
    q_flight_resampled[j] =
        pinocchio::interpolate(robot.model, q_flight_scaled[i0], q_flight_scaled[i1], alpha);
  }

  // Splice [0..k_to-1] + q_flight_resampled + [k_td+1..T-1]
  res.q_edited_ref.reserve(T - best_len + new_len);
  res.edited_contacts.left.reserve(T - best_len + new_len);
  res.edited_contacts.right.reserve(T - best_len + new_len);

  for (std::size_t k = 0; k < k_to; ++k) {
    res.q_edited_ref.push_back(q_ik[k]);
    res.edited_contacts.left.push_back(base_contacts.left[k]);
    res.edited_contacts.right.push_back(base_contacts.right[k]);
  }
  for (std::size_t j = 0; j < new_len; ++j) {
    res.q_edited_ref.push_back(q_flight_resampled[j]);
    res.edited_contacts.left.push_back(ContactPhase::Swing);
    res.edited_contacts.right.push_back(ContactPhase::Swing);
  }
  for (std::size_t k = k_td + 1; k < T; ++k) {
    res.q_edited_ref.push_back(q_ik[k]);
    ContactPhase cl = base_contacts.left[k];
    ContactPhase cr = base_contacts.right[k];
    if (k == k_td + 1) {
      if (cl == ContactPhase::Stance) cl = ContactPhase::FirstContact;
      if (cr == ContactPhase::Stance) cr = ContactPhase::FirstContact;
    }
    res.edited_contacts.left.push_back(cl);
    res.edited_contacts.right.push_back(cr);
  }

  // Run progressive KTO -> ID QP -> KDTO!
  res.kto = solve_stage2a_kto(robot, res.q_edited_ref, res.edited_contacts, fps, kto_opts);
  res.id = solve_stage2b_id_qp(robot, res.kto, res.edited_contacts, id_opts);
  res.kdto = solve_stage2c_kdto(
      robot, res.q_edited_ref, res.kto, res.id, res.edited_contacts, kdto_opts);
  res.kdto_apex_com_z = compute_max_com_z(robot, res.kdto.q_pin);
  return res;
}

ConnectMotionsResult edit_connect_standing(const RobotSpec& robot,
                                           const std::vector<Eigen::VectorXd>& q_ik,
                                           const FootContactSchedule& contacts,
                                           double fps,
                                           std::size_t prepend_frames,
                                           std::size_t append_frames,
                                           const KtoOptions& kto_opts,
                                           const IdQpOptions& id_opts,
                                           const KdtoOptions& kdto_opts) {
  if (q_ik.empty()) {
    throw std::invalid_argument("edit_connect_standing requires non-empty motion");
  }
  ConnectMotionsResult res;
  res.prepend_stand_frames = prepend_frames;
  res.append_stand_frames = append_frames;

  const double dt = 1.0 / std::max(fps, 1e-6);
  const Eigen::VectorXd q_stand_start = make_aligned_standing_q(robot, q_ik.front());
  const Eigen::VectorXd q_stand_end = make_aligned_standing_q(robot, q_ik.back());

  // Measure raw discontinuous velocity jump at the unedited splice boundary
  res.raw_boundary_vel_jump =
      (pinocchio::difference(robot.model, q_stand_start, q_ik.front()) / dt).lpNorm<Eigen::Infinity>();

  const std::size_t T_total = prepend_frames + q_ik.size() + append_frames;
  res.q_spliced_ref.reserve(T_total);
  res.spliced_contacts.left.reserve(T_total);
  res.spliced_contacts.right.reserve(T_total);

  const std::size_t hold_pre = prepend_frames / 3;
  const std::size_t ramp_pre = prepend_frames - hold_pre;
  for (std::size_t i = 0; i < prepend_frames; ++i) {
    if (i < hold_pre || ramp_pre == 0) {
      res.q_spliced_ref.push_back(q_stand_start);
    } else {
      const double u =
          static_cast<double>(i - hold_pre + 1) / static_cast<double>(ramp_pre + 1);
      res.q_spliced_ref.push_back(
          pinocchio::interpolate(robot.model, q_stand_start, q_ik.front(), min_jerk_alpha(u)));
    }
    const ContactPhase cp = (i == 0) ? ContactPhase::FirstContact : ContactPhase::Stance;
    res.spliced_contacts.left.push_back(cp);
    res.spliced_contacts.right.push_back(cp);
  }
  for (std::size_t k = 0; k < q_ik.size(); ++k) {
    res.q_spliced_ref.push_back(q_ik[k]);
    ContactPhase cl = contacts.left[k];
    ContactPhase cr = contacts.right[k];
    if (k == 0 && prepend_frames > 0) {
      if (cl == ContactPhase::FirstContact) cl = ContactPhase::Stance;
      if (cr == ContactPhase::FirstContact) cr = ContactPhase::Stance;
    }
    res.spliced_contacts.left.push_back(cl);
    res.spliced_contacts.right.push_back(cr);
  }
  const std::size_t hold_post = append_frames / 3;
  const std::size_t ramp_post = append_frames - hold_post;
  for (std::size_t i = 0; i < append_frames; ++i) {
    if (i < ramp_post && ramp_post > 0) {
      const double u = static_cast<double>(i + 1) / static_cast<double>(ramp_post + 1);
      res.q_spliced_ref.push_back(
          pinocchio::interpolate(robot.model, q_ik.back(), q_stand_end, min_jerk_alpha(u)));
    } else {
      res.q_spliced_ref.push_back(q_stand_end);
    }
    ContactPhase cl = ContactPhase::Stance;
    ContactPhase cr = ContactPhase::Stance;
    if (i == 0 && !res.spliced_contacts.left.empty()) {
      if (res.spliced_contacts.left.back() == ContactPhase::Swing) cl = ContactPhase::FirstContact;
      if (res.spliced_contacts.right.back() == ContactPhase::Swing) cr = ContactPhase::FirstContact;
    }
    res.spliced_contacts.left.push_back(cl);
    res.spliced_contacts.right.push_back(cr);
  }

  res.kto = solve_stage2a_kto(robot, res.q_spliced_ref, res.spliced_contacts, fps, kto_opts);
  res.id = solve_stage2b_id_qp(robot, res.kto, res.spliced_contacts, id_opts);
  res.kdto = solve_stage2c_kdto(
      robot, res.q_spliced_ref, res.kto, res.id, res.spliced_contacts, kdto_opts);
  for (const auto& ak : res.kdto.a) {
    res.kdto_max_acc = std::max(res.kdto_max_acc, ak.lpNorm<Eigen::Infinity>());
  }
  return res;
}

}  // namespace htmr::spark
