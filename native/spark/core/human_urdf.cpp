#include "spark/core/human_urdf.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/spatial.hpp>
#include <sstream>
#include <stdexcept>

#include "spark/math/so3.hpp"

namespace htmr::spark {
namespace {

constexpr double kMinDirectionNorm = 1e-6;
constexpr double kMinChainSpanNorm = 1e-9;

std::vector<int> chain_links(const std::vector<int>& parents, int anc, int desc) {
  std::vector<int> rev;
  int cur = desc;
  while (cur >= 0 && cur != anc) {
    rev.push_back(cur);
    cur = parents[static_cast<std::size_t>(cur)];
  }
  if (cur != anc) {
    throw std::logic_error("Skeleton chain is not ancestor -> descendant");
  }
  std::reverse(rev.begin(), rev.end());
  return rev;
}

}  // namespace

int HumanUrdfModel::link_index(const std::string& lname) const {
  const auto it = std::find(link_names.begin(), link_names.end(), lname);
  if (it == link_names.end()) {
    throw std::invalid_argument("HumanUrdfModel missing link: " + lname);
  }
  return static_cast<int>(std::distance(link_names.begin(), it));
}

std::vector<Eigen::Vector3d> HumanUrdfModel::rest_link_positions_in_A() const {
  const std::size_t nl = link_names.size();
  std::vector<Eigen::Vector3d> pos(nl, Eigen::Vector3d::Zero());
  for (std::size_t i = 0; i < nl; ++i) {
    const int p = parents[i];
    if (p < 0) {
      pos[i] = Eigen::Vector3d::Zero();
    } else {
      pos[i] = pos[static_cast<std::size_t>(p)] + local_translations[i];
    }
  }
  return pos;
}

std::string HumanUrdfModel::to_urdf_xml() const {
  std::ostringstream os;
  os << std::setprecision(12);
  os << "<robot name=\"" << name << "\">\n";
  for (std::size_t i = 0; i < link_names.size(); ++i) {
    os << "  <link name=\"" << link_names[i] << "\">\n"
       << "    <inertial>\n"
       << "      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
       << "      <mass value=\"0.1\"/>\n"
       << "      <inertia ixx=\"1e-4\" ixy=\"0\" ixz=\"0\" iyy=\"1e-4\" iyz=\"0\" izz=\"1e-4\"/>\n"
       << "    </inertial>\n"
       << "  </link>\n";
    const int p = parents[i];
    if (p >= 0) {
      const std::string& pname = link_names[static_cast<std::size_t>(p)];
      const std::string& cname = link_names[i];
      const auto& tr = local_translations[i];
      const std::string l_z = cname + "_sph_z";
      const std::string l_y = cname + "_sph_y";
      os << "  <link name=\"" << l_z << "\"/>\n"
         << "  <link name=\"" << l_y << "\"/>\n"
         << "  <joint name=\"" << cname << "_yaw\" type=\"continuous\">\n"
         << "    <origin xyz=\"" << tr.x() << " " << tr.y() << " " << tr.z()
         << "\" rpy=\"0 0 0\"/>\n"
         << "    <parent link=\"" << pname << "\"/>\n"
         << "    <child link=\"" << l_z << "\"/>\n"
         << "    <axis xyz=\"0 0 1\"/>\n"
         << "  </joint>\n"
         << "  <joint name=\"" << cname << "_pitch\" type=\"continuous\">\n"
         << "    <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
         << "    <parent link=\"" << l_z << "\"/>\n"
         << "    <child link=\"" << l_y << "\"/>\n"
         << "    <axis xyz=\"0 1 0\"/>\n"
         << "  </joint>\n"
         << "  <joint name=\"" << cname << "_roll\" type=\"continuous\">\n"
         << "    <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n"
         << "    <parent link=\"" << l_y << "\"/>\n"
         << "    <child link=\"" << cname << "\"/>\n"
         << "    <axis xyz=\"1 0 0\"/>\n"
         << "  </joint>\n";
    }
  }
  os << "</robot>\n";
  return os.str();
}

HumanUrdfModel build_human_urdf(const SkeletonSequence& seq) {
  HumanUrdfModel u;
  const std::size_t nb = seq.bone_names.size();
  u.link_names = seq.bone_names;
  u.parents = seq.parents;
  u.R_BL.resize(nb);
  u.local_translations.resize(nb, Eigen::Vector3d::Zero());

  const int lh = seq.bone_index(seq.roles.left_hip);
  const int rh = seq.bone_index(seq.roles.right_hip);
  const Eigen::Vector3d z_A = seq.rest_up.normalized();
  Eigen::Vector3d y_A = seq.rest_positions[static_cast<std::size_t>(lh)] -
                        seq.rest_positions[static_cast<std::size_t>(rh)];
  y_A -= y_A.dot(z_A) * z_A;
  if (y_A.norm() < kMinDirectionNorm) {
    y_A = Eigen::Vector3d::UnitY();
  } else {
    y_A.normalize();
  }
  const Eigen::Vector3d x_A = y_A.cross(z_A).normalized();
  u.R_WA.col(0) = x_A;
  u.R_WA.col(1) = y_A;
  u.R_WA.col(2) = z_A;

  for (std::size_t i = 0; i < nb; ++i) {
    u.R_BL[i] = seq.rest_rotations[i].transpose() * u.R_WA;
  }

  for (std::size_t i = 0; i < nb; ++i) {
    const int p = seq.parents[i];
    if (p < 0) {
      u.local_translations[i] = seq.rest_positions[i];
    } else {
      u.local_translations[i] =
          u.R_WA.transpose() *
          (seq.rest_positions[i] - seq.rest_positions[static_cast<std::size_t>(p)]);
    }
  }
  u.s_root = 1.0;
  u.human_ground_ref_z = 0.0;
  u.robot_ground_ref_z = 0.0;
  return u;
}

std::vector<HumanGeneralizedFrame> extract_human_generalized_coords(const SkeletonSequence& seq,
                                                                    const HumanUrdfModel& urdf) {
  const std::size_t T = seq.num_frames;
  const std::size_t nb = seq.bone_names.size();
  std::vector<HumanGeneralizedFrame> out(T);

  for (std::size_t k = 0; k < T; ++k) {
    auto& qk = out[k];
    Eigen::Vector3d p_root = seq.pos(k, 0);
    p_root.x() *= urdf.s_root;
    p_root.y() *= urdf.s_root;
    p_root.z() = urdf.robot_ground_ref_z + urdf.s_root * (p_root.z() - urdf.human_ground_ref_z);
    qk.root_pos = p_root;

    const Eigen::Matrix3d R_WL0 = seq.rot(k, 0) * urdf.R_BL[0];
    qk.root_quat = Eigen::Quaterniond(R_WL0).normalized();
    qk.root_rot = qk.root_quat.toRotationMatrix();

    qk.joint_rotations.resize(nb, Eigen::Matrix3d::Identity());
    qk.joint_euler_zyx.resize(nb, Eigen::Vector3d::Zero());
    for (std::size_t i = 1; i < nb; ++i) {
      const int p = urdf.parents[i];
      const Eigen::Matrix3d R_BpBc = seq.rot(k, p).transpose() * seq.rot(k, static_cast<int>(i));
      const Eigen::Matrix3d R_LpLc =
          urdf.R_BL[static_cast<std::size_t>(p)].transpose() * R_BpBc * urdf.R_BL[i];
      qk.joint_rotations[i] = R_LpLc;
      qk.joint_euler_zyx[i] = matrix_to_zyx_euler(R_LpLc);
    }
  }
  return out;
}

void replay_human_urdf(const HumanUrdfModel& urdf,
                       const std::vector<HumanGeneralizedFrame>& q_human,
                       std::vector<Eigen::Vector3d>& link_positions,
                       std::vector<Eigen::Matrix3d>& link_rotations) {
  const std::size_t T = q_human.size();
  const std::size_t nb = urdf.link_names.size();
  link_positions.resize(T * nb);
  link_rotations.resize(T * nb);

  for (std::size_t k = 0; k < T; ++k) {
    const auto& qk = q_human[k];
    link_positions[k * nb + 0] = qk.root_pos;
    link_rotations[k * nb + 0] = qk.root_quat.toRotationMatrix();
    for (std::size_t i = 1; i < nb; ++i) {
      const std::size_t p = static_cast<std::size_t>(urdf.parents[i]);
      const Eigen::Matrix3d& R_p = link_rotations[k * nb + p];
      const Eigen::Vector3d& pos_p = link_positions[k * nb + p];
      link_rotations[k * nb + i] = R_p * qk.joint_rotations[i];
      link_positions[k * nb + i] = pos_p + R_p * urdf.local_translations[i];
    }
  }
}

CalibratedReference build_calibrated_reference(const SkeletonSequence& seq, const RobotSpec& robot,
                                               bool enable_calibration) {
  CalibratedReference out;
  out.fps = seq.fps;
  out.raw_human_urdf = build_human_urdf(seq);
  out.calibrated_human_urdf = out.raw_human_urdf;
  out.calibrated_human_urdf.name = "spark_human_calibrated_" + robot.name;
  auto& cal = out.calibrated_human_urdf;
  auto& sum = out.summary;
  sum.num_end_effectors = robot.num_end_effectors();
  sum.wrist_orientation_enabled = robot.track_wrist_orientation();

  pinocchio::Data rdata_stand(robot.model);
  pinocchio::Data rdata_tpose(robot.model);
  pinocchio::forwardKinematics(robot.model, rdata_stand, robot.zero_standing_q());
  pinocchio::updateFramePlacements(robot.model, rdata_stand);
  pinocchio::forwardKinematics(robot.model, rdata_tpose, robot.tpose_q());
  pinocchio::updateFramePlacements(robot.model, rdata_tpose);

  const auto& kfid = robot.keyframe_ids;
  auto r_pos = [&](pinocchio::FrameIndex fid) -> const Eigen::Vector3d& {
    return rdata_stand.oMf[fid].translation();
  };
  auto r_rot_stand = [&](pinocchio::FrameIndex fid) -> const Eigen::Matrix3d& {
    return rdata_stand.oMf[fid].rotation();
  };
  auto r_rot_tpose = [&](pinocchio::FrameIndex fid) -> const Eigen::Matrix3d& {
    return rdata_tpose.oMf[fid].rotation();
  };

  const auto orig_rest_A = out.raw_human_urdf.rest_link_positions_in_A();
  auto h_idx = [&](const std::string& bname) { return cal.link_index(bname); };
  auto h_orig_vec = [&](int a, int b) -> Eigen::Vector3d {
    return orig_rest_A[static_cast<std::size_t>(b)] - orig_rest_A[static_cast<std::size_t>(a)];
  };

  const int i_waist = h_idx(seq.roles.waist);
  const int i_torso = h_idx(seq.roles.torso);
  const int i_lh = h_idx(seq.roles.left_hip);
  const int i_lk = h_idx(seq.roles.left_knee);
  const int i_la = h_idx(seq.roles.left_ankle);
  const int i_rh = h_idx(seq.roles.right_hip);
  const int i_rk = h_idx(seq.roles.right_knee);
  const int i_ra = h_idx(seq.roles.right_ankle);
  const int i_ls = h_idx(seq.roles.left_shoulder);
  const int i_le = h_idx(seq.roles.left_elbow);
  const int i_lw = h_idx(seq.roles.left_wrist);
  const int i_rs = h_idx(seq.roles.right_shoulder);
  const int i_re = h_idx(seq.roles.right_elbow);
  const int i_rw = h_idx(seq.roles.right_wrist);

  if (enable_calibration) {
    // Group 4: Main Body Calibration (Eq. 5-6)
    const Eigen::Vector3d pR_w_ls = r_pos(kfid.left_shoulder) - r_pos(kfid.waist);
    const Eigen::Vector3d pR_w_rs = r_pos(kfid.right_shoulder) - r_pos(kfid.waist);
    const Eigen::Vector3d pL_w_ls = h_orig_vec(i_waist, i_ls);
    const Eigen::Vector3d pL_w_rs = h_orig_vec(i_waist, i_rs);

    sum.A_waist_left_shoulder = solve_main_body_affine(pL_w_ls, pR_w_ls);
    sum.A_waist_right_shoulder = solve_main_body_affine(pL_w_rs, pR_w_rs);

    const Eigen::Matrix3d A_spine = 0.5 * (sum.A_waist_left_shoulder + sum.A_waist_right_shoulder);
    const auto spine_chain = chain_links(cal.parents, i_waist, i_torso);
    Eigen::Vector3d corrected_w_torso = Eigen::Vector3d::Zero();
    for (int idx : spine_chain) {
      cal.local_translations[static_cast<std::size_t>(idx)] =
          A_spine * out.raw_human_urdf.local_translations[static_cast<std::size_t>(idx)];
      corrected_w_torso += cal.local_translations[static_cast<std::size_t>(idx)];
    }

    auto calibrate_branch = [&](int branch_end, const Eigen::Vector3d& target_from_waist,
                                const Eigen::Matrix3d& A_side) {
      const auto branch = chain_links(cal.parents, i_torso, branch_end);
      Eigen::Vector3d branch_sum = Eigen::Vector3d::Zero();
      for (int idx : branch) {
        cal.local_translations[static_cast<std::size_t>(idx)] =
            A_side * out.raw_human_urdf.local_translations[static_cast<std::size_t>(idx)];
        branch_sum += cal.local_translations[static_cast<std::size_t>(idx)];
      }
      const Eigen::Vector3d desired_branch = target_from_waist - corrected_w_torso;
      if (!branch.empty()) {
        cal.local_translations[static_cast<std::size_t>(branch.back())] +=
            (desired_branch - branch_sum);
      }
    };
    calibrate_branch(i_ls, pR_w_ls, sum.A_waist_left_shoulder);
    calibrate_branch(i_rs, pR_w_rs, sum.A_waist_right_shoulder);

    const Eigen::Vector3d pR_w_lh = r_pos(kfid.left_hip) - r_pos(kfid.waist);
    const Eigen::Vector3d pR_w_rh = r_pos(kfid.right_hip) - r_pos(kfid.waist);
    sum.A_waist_left_hip = solve_main_body_affine(h_orig_vec(i_waist, i_lh), pR_w_lh);
    sum.A_waist_right_hip = solve_main_body_affine(h_orig_vec(i_waist, i_rh), pR_w_rh);

    auto calibrate_hip_chain = [&](int hip_idx, const Eigen::Vector3d& pR_wh,
                                   const Eigen::Matrix3d& A_hip) {
      const auto chain = chain_links(cal.parents, i_waist, hip_idx);
      Eigen::Vector3d acc = Eigen::Vector3d::Zero();
      for (int idx : chain) {
        cal.local_translations[static_cast<std::size_t>(idx)] =
            A_hip * out.raw_human_urdf.local_translations[static_cast<std::size_t>(idx)];
        acc += cal.local_translations[static_cast<std::size_t>(idx)];
      }
      if (!chain.empty()) {
        cal.local_translations[static_cast<std::size_t>(chain.back())] += (pR_wh - acc);
      }
    };
    calibrate_hip_chain(i_lh, pR_w_lh, sum.A_waist_left_hip);
    calibrate_hip_chain(i_rh, pR_w_rh, sum.A_waist_right_hip);

    // Group 3: Leg Calibration
    auto replace_chain_vec = [&](int a, int b, const Eigen::Vector3d& target_vec) {
      const auto ch = chain_links(cal.parents, a, b);
      const double denom = std::max(h_orig_vec(a, b).norm(), kMinChainSpanNorm);
      Eigen::Vector3d acc = Eigen::Vector3d::Zero();
      for (std::size_t k = 0; k < ch.size(); ++k) {
        const double w =
            ch.size() == 1
                ? 1.0
                : out.raw_human_urdf.local_translations[static_cast<std::size_t>(ch[k])].norm() /
                      denom;
        cal.local_translations[static_cast<std::size_t>(ch[k])] = w * target_vec;
        acc += cal.local_translations[static_cast<std::size_t>(ch[k])];
      }
      if (!ch.empty()) {
        cal.local_translations[static_cast<std::size_t>(ch.back())] += (target_vec - acc);
      }
    };
    replace_chain_vec(i_lh, i_lk, r_pos(kfid.left_knee) - r_pos(kfid.left_hip));
    replace_chain_vec(i_lk, i_la, r_pos(kfid.left_ankle) - r_pos(kfid.left_knee));
    replace_chain_vec(i_rh, i_rk, r_pos(kfid.right_knee) - r_pos(kfid.right_hip));
    replace_chain_vec(i_rk, i_ra, r_pos(kfid.right_ankle) - r_pos(kfid.right_knee));

    // Group 2: Arm Calibration (Eq. 4)
    auto scale_arm_segment = [&](int a, int b, double robot_seg_len) -> double {
      const double human_len = std::max(h_orig_vec(a, b).norm(), kMinChainSpanNorm);
      const double s = robot_seg_len / human_len;
      for (int idx : chain_links(cal.parents, a, b)) {
        cal.local_translations[static_cast<std::size_t>(idx)] =
            s * out.raw_human_urdf.local_translations[static_cast<std::size_t>(idx)];
      }
      return s;
    };
    sum.left_upper_arm_scale =
        scale_arm_segment(i_ls, i_le, (r_pos(kfid.left_elbow) - r_pos(kfid.left_shoulder)).norm());
    sum.left_forearm_scale =
        scale_arm_segment(i_le, i_lw, (r_pos(kfid.left_wrist) - r_pos(kfid.left_elbow)).norm());
    sum.right_upper_arm_scale = scale_arm_segment(
        i_rs, i_re, (r_pos(kfid.right_elbow) - r_pos(kfid.right_shoulder)).norm());
    sum.right_forearm_scale =
        scale_arm_segment(i_re, i_rw, (r_pos(kfid.right_wrist) - r_pos(kfid.right_elbow)).norm());

    // Group 5: Root Position Scale Calibration (Eq. 7)
    const auto corr_rest_A = cal.rest_link_positions_in_A();
    const double orig_leg_span = 0.5 * (h_orig_vec(0, i_la).norm() + h_orig_vec(0, i_ra).norm());
    const double corr_leg_span =
        0.5 * ((corr_rest_A[static_cast<std::size_t>(i_la)] - corr_rest_A[0]).norm() +
               (corr_rest_A[static_cast<std::size_t>(i_ra)] - corr_rest_A[0]).norm());
    sum.s_root = corr_leg_span / std::max(orig_leg_span, kMinChainSpanNorm);
    cal.s_root = sum.s_root;

    const double human_ankle_above_sole =
        0.5 * (seq.rest_positions[static_cast<std::size_t>(i_la)].z() +
               seq.rest_positions[static_cast<std::size_t>(i_ra)].z()) -
        seq.rest_sole_z;
    cal.human_ground_ref_z = seq.floor_z + human_ankle_above_sole;
    cal.robot_ground_ref_z = 0.5 * (r_pos(kfid.left_ankle).z() + r_pos(kfid.right_ankle).z());
  } else {
    const double orig_leg_span = 0.5 * (h_orig_vec(0, i_la).norm() + h_orig_vec(0, i_ra).norm());
    const double robot_leg_span = 0.5 * ((r_pos(kfid.left_ankle) - r_pos(kfid.waist)).norm() +
                                         (r_pos(kfid.right_ankle) - r_pos(kfid.waist)).norm());
    sum.s_root = robot_leg_span / std::max(orig_leg_span, kMinChainSpanNorm);
    for (std::size_t i = 1; i < cal.local_translations.size(); ++i) {
      cal.local_translations[i] *= sum.s_root;
    }
    cal.s_root = sum.s_root;
    const double human_ankle_above_sole =
        0.5 * (seq.rest_positions[static_cast<std::size_t>(i_la)].z() +
               seq.rest_positions[static_cast<std::size_t>(i_ra)].z()) -
        seq.rest_sole_z;
    cal.human_ground_ref_z = seq.floor_z + human_ankle_above_sole;
    cal.robot_ground_ref_z = 0.5 * (r_pos(kfid.left_ankle).z() + r_pos(kfid.right_ankle).z());
  }

  // Group 1: End Effector Orientation Calibration
  cal.ee_rot_offsets["left_ankle"] = r_rot_stand(kfid.left_ankle);
  cal.ee_rot_offsets["right_ankle"] = r_rot_stand(kfid.right_ankle);
  if (robot.track_wrist_orientation()) {
    cal.ee_rot_offsets["left_wrist"] = r_rot_tpose(kfid.left_wrist);
    cal.ee_rot_offsets["right_wrist"] = r_rot_tpose(kfid.right_wrist);
  }

  out.q_human = extract_human_generalized_coords(seq, cal);
  std::vector<Eigen::Vector3d> link_pos;
  std::vector<Eigen::Matrix3d> link_rot;
  replay_human_urdf(cal, out.q_human, link_pos, link_rot);

  const std::size_t T = seq.num_frames;
  const std::size_t nl = cal.link_names.size();
  const double dt = 1.0 / std::max(seq.fps, kMinFpsFloor);
  const auto& rkf = robot.keyframes;

  struct RoleBinding {
    const char* role;
    int human_link;
    const std::string& robot_link;
    pinocchio::FrameIndex robot_frame;
    bool track_rot;
  };
  const RoleBinding bindings[kRobotKeyframeRoleCount] = {
      {"waist", i_waist, rkf.waist, kfid.waist, false},
      {"torso", i_torso, rkf.torso, kfid.torso, false},
      {"left_hip", i_lh, rkf.left_hip, kfid.left_hip, false},
      {"left_knee", i_lk, rkf.left_knee, kfid.left_knee, false},
      {"left_ankle", i_la, rkf.left_ankle, kfid.left_ankle, true},
      {"right_hip", i_rh, rkf.right_hip, kfid.right_hip, false},
      {"right_knee", i_rk, rkf.right_knee, kfid.right_knee, false},
      {"right_ankle", i_ra, rkf.right_ankle, kfid.right_ankle, true},
      {"left_shoulder", i_ls, rkf.left_shoulder, kfid.left_shoulder, false},
      {"left_elbow", i_le, rkf.left_elbow, kfid.left_elbow, false},
      {"left_wrist", i_lw, rkf.left_wrist, kfid.left_wrist, robot.track_wrist_orientation()},
      {"right_shoulder", i_rs, rkf.right_shoulder, kfid.right_shoulder, false},
      {"right_elbow", i_re, rkf.right_elbow, kfid.right_elbow, false},
      {"right_wrist", i_rw, rkf.right_wrist, kfid.right_wrist, robot.track_wrist_orientation()},
  };

  out.targets.reserve(kRobotKeyframeRoleCount);
  for (const auto& b : bindings) {
    KeyframeTarget kt;
    kt.role = b.role;
    kt.robot_link = b.robot_link;
    kt.robot_frame = b.robot_frame;
    kt.track_orientation = b.track_rot;
    kt.positions.resize(T);
    kt.rotations.resize(T, Eigen::Matrix3d::Identity());
    kt.linear_velocities.resize(T, Eigen::Vector3d::Zero());
    kt.angular_velocities.resize(T, Eigen::Vector3d::Zero());

    const Eigen::Matrix3d R_off =
        b.track_rot ? cal.ee_rot_offsets.at(b.role) : Eigen::Matrix3d::Identity();
    for (std::size_t k = 0; k < T; ++k) {
      kt.positions[k] = link_pos[k * nl + static_cast<std::size_t>(b.human_link)];
      kt.rotations[k] = link_rot[k * nl + static_cast<std::size_t>(b.human_link)] * R_off;
    }
    for (std::size_t k = 0; k < T; ++k) {
      if (T > 1) {
        const std::size_t k0 = k > 0 ? k - 1 : 0;
        const std::size_t k1 = k + 1 < T ? k + 1 : T - 1;
        const double inv_span = 1.0 / (static_cast<double>(k1 - k0) * dt);
        kt.linear_velocities[k] = (kt.positions[k1] - kt.positions[k0]) * inv_span;
        const Eigen::Vector3d body_w =
            pinocchio::log3(kt.rotations[k0].transpose() * kt.rotations[k1]) * inv_span;
        kt.angular_velocities[k] = kt.rotations[k0] * body_w;
      }
    }
    out.targets.push_back(std::move(kt));
  }

  return out;
}

}  // namespace htmr::spark
