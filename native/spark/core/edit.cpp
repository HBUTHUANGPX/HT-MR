#include "spark/core/edit.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/spatial.hpp>
#include <stdexcept>

#include "spark/core/id_qp.hpp"
#include "spark/core/kdto.hpp"
#include "spark/core/kto.hpp"
#include "spark/math/so3.hpp"

namespace htmr::spark {
namespace {

constexpr std::size_t kMinJumpEditFrames = 6;
constexpr std::size_t kSyntheticFlightHalfSpan = 4;
constexpr double kMinComExcursionFloorM = 0.03;

double compute_com_z(const RobotSpec& robot, pinocchio::Data& data, const Eigen::VectorXd& q) {
  return pinocchio::centerOfMass(robot.model, data, q, false).z();
}

double compute_max_com_z(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& qs) {
  pinocchio::Data data(robot.model);
  double zmax = -std::numeric_limits<double>::infinity();
  for (const auto& q : qs) {
    zmax = std::max(zmax, compute_com_z(robot, data, q));
  }
  return zmax;
}

Eigen::VectorXd make_aligned_standing_q(const RobotSpec& robot, const Eigen::VectorXd& q_anchor,
                                        const StandingAlignmentConfig& cfg) {
  cfg.validate();
  pinocchio::Data data(robot.model);
  pinocchio::forwardKinematics(robot.model, data, q_anchor);
  pinocchio::updateFramePlacements(robot.model, data);
  const Eigen::Vector3d pL_anc = data.oMf[robot.left_sole_frame].translation();
  const Eigen::Vector3d pR_anc = data.oMf[robot.right_sole_frame].translation();
  const Eigen::Matrix3d RL_anc = data.oMf[robot.left_sole_frame].rotation();
  const Eigen::Matrix3d RR_anc = data.oMf[robot.right_sole_frame].rotation();

  Eigen::VectorXd q_stand = robot.neutral_standing_q();
  const Eigen::Quaterniond qa(q_anchor[kPinQuatWIdx], q_anchor[kPinQuatXIdx],
                              q_anchor[kPinQuatYIdx], q_anchor[kPinQuatZIdx]);
  const Eigen::Matrix3d Ra = qa.normalized().toRotationMatrix();
  const double yaw = std::atan2(Ra(1, 0), Ra(0, 0));
  const Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

  q_stand[0] = 0.5 * (pL_anc.x() + pR_anc.x());
  q_stand[1] = 0.5 * (pL_anc.y() + pR_anc.y());
  q_stand[kPinQuatXIdx] = q_yaw.x();
  q_stand[kPinQuatYIdx] = q_yaw.y();
  q_stand[kPinQuatZIdx] = q_yaw.z();
  q_stand[kPinQuatWIdx] = q_yaw.w();

  pinocchio::forwardKinematics(robot.model, data, q_stand);
  pinocchio::updateFramePlacements(robot.model, data);
  const double sole_z = 0.5 * (data.oMf[robot.left_sole_frame].translation().z() +
                               data.oMf[robot.right_sole_frame].translation().z());
  q_stand[2] -= sole_z;

  const Eigen::Vector3d target_pL(pL_anc.x(), pL_anc.y(), 0.0);
  const Eigen::Vector3d target_pR(pR_anc.x(), pR_anc.y(), 0.0);
  const Eigen::Matrix3d target_RL = flat_yaw_rotation(RL_anc);
  const Eigen::Matrix3d target_RR = flat_yaw_rotation(RR_anc);
  const Eigen::VectorXd q_nom = q_stand;
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  Eigen::MatrixXd JL(kFloatingBaseTangentDim, nv);
  Eigen::MatrixXd JR(kFloatingBaseTangentDim, nv);
  Eigen::MatrixXd H(nv, nv);
  Eigen::VectorXd g(nv);

  for (int it = 0; it < cfg.max_iters; ++it) {
    pinocchio::computeJointJacobians(robot.model, data, q_stand);
    pinocchio::updateFramePlacements(robot.model, data);
    JL.setZero();
    JR.setZero();
    pinocchio::getFrameJacobian(robot.model, data, robot.left_sole_frame,
                                pinocchio::LOCAL_WORLD_ALIGNED, JL);
    pinocchio::getFrameJacobian(robot.model, data, robot.right_sole_frame,
                                pinocchio::LOCAL_WORLD_ALIGNED, JR);

    H.setZero();
    H.diagonal().setConstant(cfg.reg_weight);
    g = cfg.reg_weight * pinocchio::difference(robot.model, q_nom, q_stand);
    H.diagonal().segment<3>(3).array() += cfg.orientation_upright_weight;

    auto add_foot_task = [&](pinocchio::FrameIndex sf, const Eigen::MatrixXd& J,
                             const Eigen::Vector3d& tp, const Eigen::Matrix3d& tR) {
      const auto& oMf = data.oMf[sf];
      Eigen::Matrix<double, kFloatingBaseTangentDim, 1> err;
      err.head<3>() = oMf.translation() - tp;
      err.tail<3>() = pinocchio::log3(oMf.rotation() * tR.transpose());
      H.noalias() += cfg.foot_task_weight * (J.transpose() * J);
      g.noalias() += cfg.foot_task_weight * (J.transpose() * err);
    };
    add_foot_task(robot.left_sole_frame, JL, target_pL, target_RL);
    add_foot_task(robot.right_sole_frame, JR, target_pR, target_RR);

    const Eigen::VectorXd dv = -H.ldlt().solve(g);
    q_stand = pinocchio::integrate(robot.model, q_stand, cfg.step_scale * dv);
    for (int j = 0; j < nj; ++j) {
      q_stand[kFloatingBaseConfigDim + j] =
          std::clamp(q_stand[kFloatingBaseConfigDim + j], robot.q_lower[j], robot.q_upper[j]);
    }
    if (dv.lpNorm<Eigen::Infinity>() < cfg.step_tol) break;
  }
  return q_stand;
}

}  // namespace

JumpHigherResult edit_jump_higher(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_ik,
                                  const FootContactSchedule& contacts, double fps,
                                  double height_scale, const KtoOptions& kto_opts,
                                  const IdQpOptions& id_opts, const KdtoOptions& kdto_opts) {
  if (q_ik.size() < kMinJumpEditFrames) {
    throw std::invalid_argument("edit_jump_higher requires at least 6 frames");
  }
  if (!std::isfinite(height_scale) || height_scale <= 0.0) {
    throw std::invalid_argument("edit_jump_higher requires finite positive height_scale");
  }

  JumpHigherResult res;
  res.scale_requested = height_scale;

  const std::size_t T = q_ik.size();
  std::size_t best_s = 0;
  std::size_t best_len = 0;
  std::size_t cur_s = 0;
  std::size_t cur_len = 0;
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

  FootContactSchedule base_contacts = contacts;
  if (best_len < 2) {
    const auto apex_it = std::max_element(com_z.begin(), com_z.end());
    const std::size_t apex_k = static_cast<std::size_t>(std::distance(com_z.begin(), apex_it));
    best_s = apex_k > kSyntheticFlightHalfSpan ? apex_k - kSyntheticFlightHalfSpan : 1;
    const std::size_t best_e = std::min(T - 2, apex_k + kSyntheticFlightHalfSpan);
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
  const double orig_excursion = std::max(kMinComExcursionFloorM, res.orig_apex_com_z - z_base_ref);

  std::vector<Eigen::VectorXd> q_flight_scaled(best_len);
  double new_apex_com = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < best_len; ++i) {
    const std::size_t k = k_to + i;
    const double u =
        best_len > 1 ? static_cast<double>(i) / static_cast<double>(best_len - 1) : 0.5;
    const double arch = std::sin(M_PI * u);
    const double dz_extra = (height_scale - 1.0) * orig_excursion * arch;
    q_flight_scaled[i] = q_ik[k];
    q_flight_scaled[i][2] += dz_extra;
    new_apex_com = std::max(new_apex_com, compute_com_z(robot, data, q_flight_scaled[i]));
  }
  res.edited_ref_apex_com_z = std::max(res.orig_apex_com_z, new_apex_com);
  res.com_excursion_ratio =
      std::max(1.0, (res.edited_ref_apex_com_z - z_base_ref) / orig_excursion);

  const std::size_t new_len = std::max<std::size_t>(
      best_len + 1, static_cast<std::size_t>(std::llround(std::sqrt(res.com_excursion_ratio) *
                                                          static_cast<double>(best_len))));
  res.resampled_flight_frames = new_len;

  std::vector<Eigen::VectorXd> q_flight_resampled(new_len);
  for (std::size_t j = 0; j < new_len; ++j) {
    const double s = (new_len > 1) ? (static_cast<double>(j) * static_cast<double>(best_len - 1)) /
                                         static_cast<double>(new_len - 1)
                                   : 0.0;
    const std::size_t i0 = std::min(best_len - 1, static_cast<std::size_t>(std::floor(s)));
    const std::size_t i1 = std::min(best_len - 1, i0 + 1);
    const double alpha = s - static_cast<double>(i0);
    q_flight_resampled[j] =
        pinocchio::interpolate(robot.model, q_flight_scaled[i0], q_flight_scaled[i1], alpha);
  }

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

  res.kto = solve_stage2a_kto(robot, res.q_edited_ref, res.edited_contacts, fps, kto_opts);
  res.id = solve_stage2b_id_qp(robot, res.kto, res.edited_contacts, id_opts);
  res.kdto =
      solve_stage2c_kdto(robot, res.q_edited_ref, res.kto, res.id, res.edited_contacts, kdto_opts);
  res.kdto_apex_com_z = compute_max_com_z(robot, res.kdto.q_pin);
  return res;
}

ConnectMotionsResult edit_connect_standing(const RobotSpec& robot,
                                           const std::vector<Eigen::VectorXd>& q_ik,
                                           const FootContactSchedule& contacts, double fps,
                                           std::size_t prepend_frames, std::size_t append_frames,
                                           const KtoOptions& kto_opts, const IdQpOptions& id_opts,
                                           const KdtoOptions& kdto_opts,
                                           const StandingAlignmentConfig& align_cfg) {
  if (q_ik.empty()) {
    throw std::invalid_argument("edit_connect_standing requires non-empty motion");
  }
  ConnectMotionsResult res;
  res.prepend_stand_frames = prepend_frames;
  res.append_stand_frames = append_frames;

  const double dt = 1.0 / std::max(fps, kMinFpsFloor);
  const Eigen::VectorXd q_stand_start = make_aligned_standing_q(robot, q_ik.front(), align_cfg);
  const Eigen::VectorXd q_stand_end = make_aligned_standing_q(robot, q_ik.back(), align_cfg);

  res.raw_boundary_vel_jump = (pinocchio::difference(robot.model, q_stand_start, q_ik.front()) / dt)
                                  .lpNorm<Eigen::Infinity>();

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
      const double u = static_cast<double>(i - hold_pre + 1) / static_cast<double>(ramp_pre + 1);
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
  res.kdto = solve_stage2c_kdto(robot, res.q_spliced_ref, res.kto, res.id, res.spliced_contacts,
                                kdto_opts);
  for (const auto& ak : res.kdto.a) {
    res.kdto_max_acc = std::max(res.kdto_max_acc, ak.lpNorm<Eigen::Infinity>());
  }
  return res;
}

}  // namespace htmr::spark
