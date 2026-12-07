#pragma once
#include "mesh_aabb.hpp"
#include "../emr/kinematics/robot.hpp"
#include <pinocchio/multibody.hpp>
#include <Eigen/Core>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace htmr::spark {

struct CollisionLinkPair {
  std::string link_a;
  std::string link_b;
  pinocchio::FrameIndex frame_a = 0;
  pinocchio::FrameIndex frame_b = 0;
  double min_distance = 0.08;
};

struct RobotKeyframes {
  std::string waist;
  std::string torso;
  std::string left_hip, left_knee, left_ankle;
  std::string right_hip, right_knee, right_ankle;
  std::string left_shoulder, left_elbow, left_wrist;
  std::string right_shoulder, right_elbow, right_wrist;

  std::vector<std::pair<std::string, std::string>> all_named_links() const;
};

struct RobotSpec {
  std::string name;
  std::filesystem::path repo_root;
  std::filesystem::path config_path;
  std::filesystem::path urdf_path;
  std::string root_link;
  double default_base_height = 0.75;
  double ankle_sole_offset_z = -0.035;
  double friction_mu = 0.7;
  double velocity_limit_override = 14.9;

  RobotKeyframes keyframes;
  std::map<std::string, double> tpose_joint_overrides;
  std::map<std::string, double> standing_joint_overrides;

  // Pinocchio floating-base model:
  // q = [px, py, pz, qx, qy, qz, qw, joints...] (nq = 7 + nj)
  // v = [vx_local, vy_local, vz_local, wx_local, wy_local, wz_local, djoints...] (nv = 6 + nj)
  pinocchio::Model model;
  std::vector<std::string> actuated_joint_names;
  Eigen::VectorXd q_lower, q_upper, v_limit, tau_limit;

  // Automatically detected wrist rotational DoFs (between elbow and wrist)
  int left_wrist_rot_dofs = 0;
  int right_wrist_rot_dofs = 0;
  bool track_wrist_orientation() const {
    return left_wrist_rot_dofs >= 3 && right_wrist_rot_dofs >= 3;
  }
  int num_end_effectors() const { return track_wrist_orientation() ? 4 : 2; }

  FootSupportBox left_foot_box;
  FootSupportBox right_foot_box;
  pinocchio::FrameIndex left_sole_frame = 0;
  pinocchio::FrameIndex right_sole_frame = 0;

  std::vector<CollisionLinkPair> collision_pairs;

  pinocchio::FrameIndex require_frame(const std::string& link_name) const;
  Eigen::VectorXd zero_standing_q() const;
  Eigen::VectorXd neutral_standing_q() const;
  Eigen::VectorXd tpose_q() const;

  // Convert between HT-MR convention [px,py,pz, qw,qx,qy,qz, joints...] and
  // Pinocchio convention [px,py,pz, qx,qy,qz,qw, joints...].
  Eigen::VectorXd to_htmr_q(const Eigen::VectorXd& q_pin) const;
  Eigen::VectorXd from_htmr_q(const Eigen::VectorXd& q_htmr) const;
};

struct SparkRoots {
  std::filesystem::path package_root;
  std::filesystem::path config_dir;
  std::filesystem::path assets_dir;
};

// Resolution priority (aligned with EMR registry conventions):
// Configs: SPARK_CONFIG_DIR > explicit repo_root/configs/spark > cwd/configs/spark
//          > executable-relative ../share/htmr/configs/spark
// Assets:  SPARK_ASSETS_DIR > EMR_ASSETS_DIR > repo_root
SparkRoots resolve_spark_roots(const std::filesystem::path& repo_root = {});

std::string canonical_robot_name(const std::string& robot_or_alias);

RobotSpec load_robot_spec(const std::string& robot_or_config,
                          const std::filesystem::path& repo_root = {});

}  // namespace htmr::spark
