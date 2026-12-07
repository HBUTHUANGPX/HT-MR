#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"

namespace htmr::spark {
namespace {

void require_positive(double val, const char* name) {
  if (!std::isfinite(val) || val <= 0.0) {
    throw std::invalid_argument(std::string("Config parameter must be finite and > 0: ") + name);
  }
}

void require_nonnegative(double val, const char* name) {
  if (!std::isfinite(val) || val < 0.0) {
    throw std::invalid_argument(std::string("Config parameter must be finite and >= 0: ") + name);
  }
}

}  // namespace

void ContactDetectionConfig::validate() const {
  require_positive(height_thresh_m, "ContactDetectionConfig::height_thresh_m");
  require_positive(speed_thresh_mps, "ContactDetectionConfig::speed_thresh_mps");
  require_nonnegative(grounded_support_height_m,
                      "ContactDetectionConfig::grounded_support_height_m");
  if (!std::isfinite(floor_percentile) || floor_percentile < 0.0 || floor_percentile >= 1.0) {
    throw std::invalid_argument("ContactDetectionConfig::floor_percentile must be in [0, 1)");
  }
}

void IkOptions::validate() const {
  require_nonnegative(w_pos, "IkOptions::w_pos");
  require_nonnegative(w_rot, "IkOptions::w_rot");
  require_nonnegative(w_pelvis_rot, "IkOptions::w_pelvis_rot");
  require_nonnegative(w_joint_reg, "IkOptions::w_joint_reg");
  require_nonnegative(w_posture_reg, "IkOptions::w_posture_reg");
  require_positive(base_damping, "IkOptions::base_damping");
  if (max_iters_first_frame <= 0 || max_iters_per_frame <= 0 || line_search_max_steps <= 0 ||
      qp_max_iter <= 0) {
    throw std::invalid_argument("IkOptions iteration counts must be > 0");
  }
  require_positive(qp_eps_abs, "IkOptions::qp_eps_abs");
  require_positive(step_tol, "IkOptions::step_tol");
}

void NlpTrustRegionConfig::validate() const {
  require_positive(base_pos_bound_m, "NlpTrustRegionConfig::base_pos_bound_m");
  require_positive(base_rot_bound_rad, "NlpTrustRegionConfig::base_rot_bound_rad");
  require_positive(base_vel_bound, "NlpTrustRegionConfig::base_vel_bound");
  require_positive(max_wrench_torque_nm, "NlpTrustRegionConfig::max_wrench_torque_nm");
}

void IpoptSolverConfig::validate() const {
  if (lbfgs_history <= 0 || acceptable_iter < 0) {
    throw std::invalid_argument("IpoptSolverConfig history/acceptable_iter invalid");
  }
  require_positive(acceptable_tol, "IpoptSolverConfig::acceptable_tol");
  require_positive(acceptable_constr_viol_tol, "IpoptSolverConfig::acceptable_constr_viol_tol");
  require_positive(acceptable_dual_inf_tol, "IpoptSolverConfig::acceptable_dual_inf_tol");
  require_positive(acceptable_compl_inf_tol, "IpoptSolverConfig::acceptable_compl_inf_tol");
  require_positive(acceptable_obj_change_tol, "IpoptSolverConfig::acceptable_obj_change_tol");
}

void KtoOptions::validate() const {
  require_nonnegative(w_base_pos, "KtoOptions::w_base_pos");
  require_nonnegative(w_base_rot, "KtoOptions::w_base_rot");
  require_nonnegative(w_joint_pos, "KtoOptions::w_joint_pos");
  require_nonnegative(w_base_vel, "KtoOptions::w_base_vel");
  require_nonnegative(w_joint_vel, "KtoOptions::w_joint_vel");
  require_nonnegative(w_base_acc, "KtoOptions::w_base_acc");
  require_nonnegative(w_joint_acc, "KtoOptions::w_joint_acc");
  require_positive(flat_cos_tol, "KtoOptions::flat_cos_tol");
  require_positive(ipopt_tol, "KtoOptions::ipopt_tol");
  if (max_iter <= 0 || window_size == 0 || min_window_size == 0) {
    throw std::invalid_argument("KtoOptions max_iter and window sizes must be > 0");
  }
  trust_region.validate();
  ipopt.validate();
}

void IdQpOptions::validate() const {
  require_nonnegative(w_base_acc, "IdQpOptions::w_base_acc");
  require_nonnegative(w_joint_acc, "IdQpOptions::w_joint_acc");
  require_nonnegative(w_torque, "IdQpOptions::w_torque");
  require_nonnegative(w_wrench_force, "IdQpOptions::w_wrench_force");
  require_nonnegative(w_wrench_torque, "IdQpOptions::w_wrench_torque");
  require_nonnegative(w_stance_acc, "IdQpOptions::w_stance_acc");
  require_positive(hard_ineq_penalty, "IdQpOptions::hard_ineq_penalty");
  require_positive(max_normal_force, "IdQpOptions::max_normal_force");
  require_positive(qp_eps_abs, "IdQpOptions::qp_eps_abs");
  if (qp_max_iter <= 0) {
    throw std::invalid_argument("IdQpOptions::qp_max_iter must be > 0");
  }
}

void KdtoOptions::validate() const {
  require_nonnegative(w_base_pos, "KdtoOptions::w_base_pos");
  require_nonnegative(w_base_rot, "KdtoOptions::w_base_rot");
  require_nonnegative(w_joint_pos, "KdtoOptions::w_joint_pos");
  require_nonnegative(w_base_vel, "KdtoOptions::w_base_vel");
  require_nonnegative(w_joint_vel, "KdtoOptions::w_joint_vel");
  require_nonnegative(w_base_acc, "KdtoOptions::w_base_acc");
  require_nonnegative(w_joint_acc, "KdtoOptions::w_joint_acc");
  require_nonnegative(w_torque, "KdtoOptions::w_torque");
  require_nonnegative(w_wrench_force, "KdtoOptions::w_wrench_force");
  require_nonnegative(w_wrench_torque, "KdtoOptions::w_wrench_torque");
  require_positive(flat_cos_tol, "KdtoOptions::flat_cos_tol");
  require_positive(max_normal_force, "KdtoOptions::max_normal_force");
  require_positive(ipopt_tol, "KdtoOptions::ipopt_tol");
  if (max_iter <= 0 || window_size == 0 || min_window_size == 0) {
    throw std::invalid_argument("KdtoOptions max_iter and window sizes must be > 0");
  }
  trust_region.validate();
  ipopt.validate();
}

void StandingAlignmentConfig::validate() const {
  if (max_iters <= 0) {
    throw std::invalid_argument("StandingAlignmentConfig::max_iters must be > 0");
  }
  require_positive(reg_weight, "StandingAlignmentConfig::reg_weight");
  require_nonnegative(orientation_upright_weight,
                      "StandingAlignmentConfig::orientation_upright_weight");
  require_positive(foot_task_weight, "StandingAlignmentConfig::foot_task_weight");
  require_positive(step_scale, "StandingAlignmentConfig::step_scale");
  require_positive(step_tol, "StandingAlignmentConfig::step_tol");
}

int SkeletonSequence::bone_index(const std::string& name) const {
  const auto it = std::find(bone_names.begin(), bone_names.end(), name);
  if (it == bone_names.end()) {
    throw std::invalid_argument("Human skeleton missing bone: " + name);
  }
  return static_cast<int>(std::distance(bone_names.begin(), it));
}

SkeletonSequence SkeletonSequence::slice(std::size_t start, std::size_t count) const {
  if (start >= num_frames) throw std::out_of_range("slice start out of range");
  const std::size_t end = std::min(num_frames, start + count);
  const std::size_t T = end - start;
  const std::size_t nb = bone_names.size();
  SkeletonSequence out = *this;
  out.num_frames = T;
  out.positions.assign(positions.begin() + static_cast<std::ptrdiff_t>(start * nb),
                       positions.begin() + static_cast<std::ptrdiff_t>(end * nb));
  out.rotations.assign(rotations.begin() + static_cast<std::ptrdiff_t>(start * nb),
                       rotations.begin() + static_cast<std::ptrdiff_t>(end * nb));
  out.contacts = detect_foot_contacts(out);
  return out;
}

SkeletonSequence SkeletonSequence::subsample(std::size_t stride) const {
  if (stride == 0) throw std::invalid_argument("stride must be positive");
  if (stride == 1) return *this;
  const std::size_t nb = bone_names.size();
  const std::size_t T = (num_frames + stride - 1) / stride;
  SkeletonSequence out = *this;
  out.fps = fps / static_cast<double>(stride);
  out.num_frames = T;
  out.positions.resize(T * nb);
  out.rotations.resize(T * nb);
  for (std::size_t k = 0; k < T; ++k) {
    const std::size_t src_k = k * stride;
    std::copy_n(positions.begin() + static_cast<std::ptrdiff_t>(src_k * nb), nb,
                out.positions.begin() + static_cast<std::ptrdiff_t>(k * nb));
    std::copy_n(rotations.begin() + static_cast<std::ptrdiff_t>(src_k * nb), nb,
                out.rotations.begin() + static_cast<std::ptrdiff_t>(k * nb));
  }
  out.contacts = detect_foot_contacts(out);
  return out;
}

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq,
                                         const ContactDetectionConfig& cfg) {
  cfg.validate();
  FootContactSchedule out;
  const std::size_t T = seq.num_frames;
  out.left.assign(T, ContactPhase::Swing);
  out.right.assign(T, ContactPhase::Swing);
  if (T == 0) return out;

  const int la = seq.bone_index(seq.roles.left_ankle);
  const int lf = seq.bone_index(seq.roles.left_foot);
  const int ra = seq.bone_index(seq.roles.right_ankle);
  const int rf = seq.bone_index(seq.roles.right_foot);

  double ankle_rest_offset_l = 0.0;
  double ankle_rest_offset_r = 0.0;
  if (seq.rest_positions.size() == seq.bone_names.size()) {
    ankle_rest_offset_l = std::max(0.0, seq.rest_positions[static_cast<std::size_t>(la)].z() -
                                            seq.rest_positions[static_cast<std::size_t>(lf)].z());
    ankle_rest_offset_r = std::max(0.0, seq.rest_positions[static_cast<std::size_t>(ra)].z() -
                                            seq.rest_positions[static_cast<std::size_t>(rf)].z());
  }

  auto foot_effective_z = [&](std::size_t k, int ank, int toe, double ank_offset) {
    return std::min(seq.pos(k, ank).z() - ank_offset, seq.pos(k, toe).z());
  };

  std::vector<double> zs;
  zs.reserve(T * 2);
  for (std::size_t k = 0; k < T; ++k) {
    zs.push_back(foot_effective_z(k, la, lf, ankle_rest_offset_l));
    zs.push_back(foot_effective_z(k, ra, rf, ankle_rest_offset_r));
  }
  std::sort(zs.begin(), zs.end());
  const std::size_t p_idx =
      std::min(zs.size() - 1,
               static_cast<std::size_t>(static_cast<double>(zs.size()) * cfg.floor_percentile));
  const double z_floor = zs[p_idx];
  const double dt = 1.0 / std::max(seq.fps, 1e-6);

  auto joint_speed = [&](std::size_t k, int bone) {
    if (T <= 1) return 0.0;
    const std::size_t k0 = k > 0 ? k - 1 : 0;
    const std::size_t k1 = k + 1 < T ? k + 1 : T - 1;
    const double span = static_cast<double>(k1 - k0) * dt;
    return (seq.pos(k1, bone) - seq.pos(k0, bone)).norm() / std::max(span, 1e-9);
  };

  std::vector<double> h_left(T, 0.0);
  std::vector<double> h_right(T, 0.0);

  auto classify_side = [&](int ank, int toe, double ank_offset, std::vector<ContactPhase>& dst,
                           std::vector<double>& h_out) {
    std::vector<bool> raw(T, false);
    for (std::size_t k = 0; k < T; ++k) {
      const double ha = (seq.pos(k, ank).z() - ank_offset) - z_floor;
      const double ht = seq.pos(k, toe).z() - z_floor;
      h_out[k] = std::min(ha, ht);
      const double va = joint_speed(k, ank);
      const double vt = joint_speed(k, toe);
      const bool ank_planted = (ha <= cfg.height_thresh_m) && (va <= cfg.speed_thresh_mps);
      const bool toe_planted = (ht <= cfg.height_thresh_m) && (vt <= cfg.speed_thresh_mps);
      raw[k] = ank_planted || toe_planted;
    }
    for (std::size_t k = 1; k + 1 < T; ++k) {
      if (!raw[k] && raw[k - 1] && raw[k + 1]) raw[k] = true;
    }
    for (std::size_t k = 1; k + 1 < T; ++k) {
      if (raw[k] && !raw[k - 1] && !raw[k + 1]) raw[k] = false;
    }
    for (std::size_t k = 0; k < T; ++k) {
      if (!raw[k]) {
        dst[k] = ContactPhase::Swing;
      } else if (k == 0 || !raw[k - 1]) {
        dst[k] = ContactPhase::FirstContact;
      } else {
        dst[k] = ContactPhase::Stance;
      }
    }
  };

  classify_side(la, lf, ankle_rest_offset_l, out.left, h_left);
  classify_side(ra, rf, ankle_rest_offset_r, out.right, h_right);

  // Disambiguate true aerial flight (both feet lifted clear of the floor) from grounded
  // pivots/spins/shuffles where a supporting foot remains on the floor while rotating faster than
  // the strict zero-slip Stance threshold. Assigning FirstContact keeps the supporting sole flat
  // at z = 0 with an active 6D CWC wrench without over-constraining yaw pivot velocity.
  if (cfg.grounded_support_height_m > 0.0) {
    for (std::size_t k = 0; k < T; ++k) {
      if (out.left[k] == ContactPhase::Swing && out.right[k] == ContactPhase::Swing) {
        if (std::min(h_left[k], h_right[k]) <= cfg.grounded_support_height_m) {
          if (h_left[k] <= h_right[k]) {
            out.left[k] = ContactPhase::FirstContact;
          } else {
            out.right[k] = ContactPhase::FirstContact;
          }
        }
      }
    }
  }
  return out;
}

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq, double height_thresh,
                                         double speed_thresh) {
  ContactDetectionConfig cfg;
  cfg.height_thresh_m = height_thresh;
  cfg.speed_thresh_mps = speed_thresh;
  return detect_foot_contacts(seq, cfg);
}

}  // namespace htmr::spark
