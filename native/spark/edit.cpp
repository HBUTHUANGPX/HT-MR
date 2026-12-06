#include "edit.hpp"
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

// Build a neutral standing pose aligned in horizontal (x, y, yaw) with a reference frame q_anchor.
Eigen::VectorXd make_aligned_standing_q(const RobotSpec& robot, const Eigen::VectorXd& q_anchor) {
  Eigen::VectorXd q_stand = robot.neutral_standing_q();
  // Extract yaw from q_anchor quaternion [qx, qy, qz, qw]
  const Eigen::Quaterniond qa(q_anchor[6], q_anchor[3], q_anchor[4], q_anchor[5]);
  const Eigen::Matrix3d Ra = qa.normalized().toRotationMatrix();
  const double yaw = std::atan2(Ra(1, 0), Ra(0, 0));
  const Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));

  q_stand[0] = q_anchor[0];
  q_stand[1] = q_anchor[1];
  q_stand[3] = q_yaw.x();
  q_stand[4] = q_yaw.y();
  q_stand[5] = q_yaw.z();
  q_stand[6] = q_yaw.w();

  // Calibrate z so soles touch z = 0 cleanly
  pinocchio::Data data(robot.model);
  pinocchio::forwardKinematics(robot.model, data, q_stand);
  pinocchio::updateFramePlacements(robot.model, data);
  const double sole_z = 0.5 * (data.oMf[robot.left_sole_frame].translation().z() +
                               data.oMf[robot.right_sole_frame].translation().z());
  q_stand[2] -= sole_z;
  return q_stand;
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

  for (std::size_t i = 0; i < prepend_frames; ++i) {
    res.q_spliced_ref.push_back(q_stand_start);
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
  for (std::size_t i = 0; i < append_frames; ++i) {
    res.q_spliced_ref.push_back(q_stand_end);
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
