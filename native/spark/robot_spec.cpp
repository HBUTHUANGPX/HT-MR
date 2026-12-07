#include "robot_spec.hpp"
#include <nlohmann/json.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <fstream>
#include <stdexcept>

namespace htmr::spark {
namespace {

int count_rotational_dofs_between(const pinocchio::Model& model,
                                  const std::string& ancestor_link,
                                  const std::string& descendant_link) {
  if (!model.existFrame(ancestor_link) || !model.existFrame(descendant_link)) {
    throw std::invalid_argument("Missing arm link frame in Pinocchio model: " +
                                ancestor_link + " -> " + descendant_link);
  }
  const auto anc_joint = model.frames[model.getFrameId(ancestor_link)].parentJoint;
  auto cur_joint = model.frames[model.getFrameId(descendant_link)].parentJoint;
  int rot_dofs = 0;
  while (cur_joint != 0 && cur_joint != anc_joint) {
    rot_dofs += model.nvs[cur_joint];
    cur_joint = model.parents[cur_joint];
  }
  return rot_dofs;
}

}  // namespace

std::vector<std::pair<std::string, std::string>> RobotKeyframes::all_named_links() const {
  return {
      {"waist", waist},
      {"torso", torso},
      {"left_hip", left_hip},
      {"left_knee", left_knee},
      {"left_ankle", left_ankle},
      {"right_hip", right_hip},
      {"right_knee", right_knee},
      {"right_ankle", right_ankle},
      {"left_shoulder", left_shoulder},
      {"left_elbow", left_elbow},
      {"left_wrist", left_wrist},
      {"right_shoulder", right_shoulder},
      {"right_elbow", right_elbow},
      {"right_wrist", right_wrist},
  };
}

pinocchio::FrameIndex RobotSpec::require_frame(const std::string& link_name) const {
  if (!model.existFrame(link_name)) {
    throw std::invalid_argument("Robot '" + name + "' missing frame: " + link_name);
  }
  return model.getFrameId(link_name);
}

Eigen::VectorXd RobotSpec::zero_standing_q() const {
  Eigen::VectorXd q = pinocchio::neutral(model);
  q[2] = default_base_height;
  return q;
}

Eigen::VectorXd RobotSpec::neutral_standing_q() const {
  Eigen::VectorXd q = zero_standing_q();
  for (const auto& [jname, val] : standing_joint_overrides) {
    if (!model.existJointName(jname)) continue;
    const auto jid = model.getJointId(jname);
    q[model.idx_qs[jid]] = val;
  }
  return q;
}

Eigen::VectorXd RobotSpec::tpose_q() const {
  Eigen::VectorXd q = zero_standing_q();
  for (const auto& [jname, val] : tpose_joint_overrides) {
    if (!model.existJointName(jname)) continue;
    const auto jid = model.getJointId(jname);
    q[model.idx_qs[jid]] = val;
  }
  return q;
}

Eigen::VectorXd RobotSpec::to_htmr_q(const Eigen::VectorXd& q_pin) const {
  Eigen::VectorXd out(q_pin.size());
  out.head<3>() = q_pin.head<3>();
  // Pinocchio FreeFlyer stores [qx, qy, qz, qw] at indices [3,4,5,6]
  out[3] = q_pin[6];
  out[4] = q_pin[3];
  out[5] = q_pin[4];
  out[6] = q_pin[5];
  out.tail(q_pin.size() - 7) = q_pin.tail(q_pin.size() - 7);
  return out;
}

Eigen::VectorXd RobotSpec::from_htmr_q(const Eigen::VectorXd& q_htmr) const {
  Eigen::VectorXd out(q_htmr.size());
  out.head<3>() = q_htmr.head<3>();
  out[3] = q_htmr[4];
  out[4] = q_htmr[5];
  out[5] = q_htmr[6];
  out[6] = q_htmr[3];
  out.tail(q_htmr.size() - 7) = q_htmr.tail(q_htmr.size() - 7);
  return out;
}

RobotSpec load_robot_spec(const std::string& robot_or_config,
                          const std::filesystem::path& repo_root) {
  namespace fs = std::filesystem;
  fs::path cfg_path = robot_or_config;
  if (!fs::exists(cfg_path)) {
    cfg_path = repo_root / "configs" / "spark" / "robots" / (robot_or_config + ".json");
  }
  if (!fs::exists(cfg_path)) {
    throw std::runtime_error("Cannot find SPARK robot config: " + robot_or_config);
  }
  std::ifstream in(cfg_path);
  nlohmann::json j = nlohmann::json::parse(in);

  RobotSpec spec;
  spec.repo_root = fs::absolute(repo_root);
  spec.config_path = fs::absolute(cfg_path);
  spec.name = j.at("name").get<std::string>();
  spec.urdf_path = spec.repo_root / j.at("urdf").get<std::string>();
  spec.root_link = j.at("root_link").get<std::string>();
  spec.default_base_height = j.value("default_base_height", 0.75);
  spec.ankle_sole_offset_z = j.value("ankle_sole_offset_z", -0.035);
  spec.friction_mu = j.value("friction_mu", 0.7);
  spec.velocity_limit_override = j.value("velocity_limit_override", 14.9);

  const auto& kf = j.at("keyframes");
  spec.keyframes.waist = kf.at("waist").get<std::string>();
  spec.keyframes.torso = kf.at("torso").get<std::string>();
  spec.keyframes.left_hip = kf.at("left_hip").get<std::string>();
  spec.keyframes.left_knee = kf.at("left_knee").get<std::string>();
  spec.keyframes.left_ankle = kf.at("left_ankle").get<std::string>();
  spec.keyframes.right_hip = kf.at("right_hip").get<std::string>();
  spec.keyframes.right_knee = kf.at("right_knee").get<std::string>();
  spec.keyframes.right_ankle = kf.at("right_ankle").get<std::string>();
  spec.keyframes.left_shoulder = kf.at("left_shoulder").get<std::string>();
  spec.keyframes.left_elbow = kf.at("left_elbow").get<std::string>();
  spec.keyframes.left_wrist = kf.at("left_wrist").get<std::string>();
  spec.keyframes.right_shoulder = kf.at("right_shoulder").get<std::string>();
  spec.keyframes.right_elbow = kf.at("right_elbow").get<std::string>();
  spec.keyframes.right_wrist = kf.at("right_wrist").get<std::string>();

  if (j.contains("tpose_joint_overrides")) {
    for (auto it = j["tpose_joint_overrides"].begin();
         it != j["tpose_joint_overrides"].end(); ++it) {
      spec.tpose_joint_overrides[it.key()] = it.value().get<double>();
    }
  }
  if (j.contains("standing_joint_overrides")) {
    for (auto it = j["standing_joint_overrides"].begin();
         it != j["standing_joint_overrides"].end(); ++it) {
      spec.standing_joint_overrides[it.key()] = it.value().get<double>();
    }
  }

  if (!fs::exists(spec.urdf_path)) {
    throw std::runtime_error("URDF not found: " + spec.urdf_path.string());
  }
  pinocchio::urdf::buildModel(spec.urdf_path.string(),
                              pinocchio::JointModelFreeFlyer(), spec.model);

  const int nj = spec.model.nv - 6;
  spec.actuated_joint_names.reserve(static_cast<std::size_t>(nj));
  for (pinocchio::JointIndex jid = 2; jid < spec.model.joints.size(); ++jid) {
    if (spec.model.nvs[jid] == 1) {
      spec.actuated_joint_names.push_back(spec.model.names[jid]);
    }
  }

  spec.q_lower = spec.model.lowerPositionLimit.tail(nj);
  spec.q_upper = spec.model.upperPositionLimit.tail(nj);
  if (j.contains("joint_limit_overrides")) {
    for (auto it = j["joint_limit_overrides"].begin();
         it != j["joint_limit_overrides"].end(); ++it) {
      const std::string& jname = it.key();
      const double lo = it.value().at(0).get<double>();
      const double hi = it.value().at(1).get<double>();
      for (int i = 0; i < nj; ++i) {
        if (spec.actuated_joint_names[static_cast<std::size_t>(i)] == jname) {
          spec.q_lower[i] = std::max(spec.q_lower[i], lo);
          spec.q_upper[i] = std::min(spec.q_upper[i], hi);
        }
      }
    }
  }
  spec.v_limit = spec.model.velocityLimit.tail(nj);
  for (int i = 0; i < nj; ++i) {
    if (spec.velocity_limit_override > 0.0) {
      spec.v_limit[i] = std::min(spec.v_limit[i], spec.velocity_limit_override);
    }
  }
  spec.tau_limit = spec.model.effortLimit.tail(nj);

  // Validate all keyframe links exist
  for (const auto& [role, lname] : spec.keyframes.all_named_links()) {
    (void)role;
    spec.require_frame(lname);
  }

  spec.left_wrist_rot_dofs = count_rotational_dofs_between(
      spec.model, spec.keyframes.left_elbow, spec.keyframes.left_wrist);
  spec.right_wrist_rot_dofs = count_rotational_dofs_between(
      spec.model, spec.keyframes.right_elbow, spec.keyframes.right_wrist);

  // Extract foot support rectangles (X, Y) from foot STL/OBJ meshes
  const auto& fm = j.at("foot_meshes");
  spec.left_foot_box = extract_foot_support_box(
      spec.repo_root / fm.at("left").get<std::string>(), spec.ankle_sole_offset_z);
  spec.right_foot_box = extract_foot_support_box(
      spec.repo_root / fm.at("right").get<std::string>(), spec.ankle_sole_offset_z);

  // Add explicit operational sole frames right at the bottom center of each foot
  const auto l_ank_fid = spec.require_frame(spec.keyframes.left_ankle);
  const auto r_ank_fid = spec.require_frame(spec.keyframes.right_ankle);
  const auto& l_ank_f = spec.model.frames[l_ank_fid];
  const auto& r_ank_f = spec.model.frames[r_ank_fid];
  pinocchio::SE3 l_sole_rel(Eigen::Matrix3d::Identity(),
                            spec.left_foot_box.sole_center_in_ankle);
  pinocchio::SE3 r_sole_rel(Eigen::Matrix3d::Identity(),
                            spec.right_foot_box.sole_center_in_ankle);
  spec.left_sole_frame = spec.model.addFrame(pinocchio::Frame(
      "spark_left_sole", l_ank_f.parentJoint, l_ank_fid,
      l_ank_f.placement * l_sole_rel, pinocchio::OP_FRAME));
  spec.right_sole_frame = spec.model.addFrame(pinocchio::Frame(
      "spark_right_sole", r_ank_f.parentJoint, r_ank_fid,
      r_ank_f.placement * r_sole_rel, pinocchio::OP_FRAME));

  // Auto-calibrate standing base height so soles sit exactly at z = 0 in neutral pose
  {
    pinocchio::Data data(spec.model);
    Eigen::VectorXd q0 = pinocchio::neutral(spec.model);
    q0[2] = 0.0;
    pinocchio::forwardKinematics(spec.model, data, q0);
    pinocchio::updateFramePlacements(spec.model, data);
    const double sole_z = 0.5 * (data.oMf[spec.left_sole_frame].translation().z() +
                                 data.oMf[spec.right_sole_frame].translation().z());
    spec.default_base_height = -sole_z;
  }

  if (j.contains("collision_pairs")) {
    for (const auto& item : j["collision_pairs"]) {
      CollisionLinkPair cp;
      cp.link_a = item.at(0).get<std::string>();
      cp.link_b = item.at(1).get<std::string>();
      cp.min_distance = item.at(2).get<double>();
      cp.frame_a = spec.require_frame(cp.link_a);
      cp.frame_b = spec.require_frame(cp.link_b);
      spec.collision_pairs.push_back(cp);
    }
  }

  return spec;
}

}  // namespace htmr::spark
