#pragma once

#include <Eigen/Core>
#include <filesystem>
#include <functional>
#include <map>
#include <pinocchio/multibody.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "spark/contracts/constants.hpp"
#include "spark/math/mesh_aabb.hpp"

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
  std::string left_hip;
  std::string left_knee;
  std::string left_ankle;
  std::string right_hip;
  std::string right_knee;
  std::string right_ankle;
  std::string left_shoulder;
  std::string left_elbow;
  std::string left_wrist;
  std::string right_shoulder;
  std::string right_elbow;
  std::string right_wrist;

  std::vector<std::pair<std::string, std::string>> all_named_links() const;
};

// Pre-cached frame indices resolved once at RobotSpec construction (Rule 5).
struct RobotKeyframeIndices {
  pinocchio::FrameIndex waist = 0;
  pinocchio::FrameIndex torso = 0;
  pinocchio::FrameIndex left_hip = 0;
  pinocchio::FrameIndex left_knee = 0;
  pinocchio::FrameIndex left_ankle = 0;
  pinocchio::FrameIndex right_hip = 0;
  pinocchio::FrameIndex right_knee = 0;
  pinocchio::FrameIndex right_ankle = 0;
  pinocchio::FrameIndex left_shoulder = 0;
  pinocchio::FrameIndex left_elbow = 0;
  pinocchio::FrameIndex left_wrist = 0;
  pinocchio::FrameIndex right_shoulder = 0;
  pinocchio::FrameIndex right_elbow = 0;
  pinocchio::FrameIndex right_wrist = 0;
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
  RobotKeyframeIndices keyframe_ids;
  std::map<std::string, double> tpose_joint_overrides;
  std::map<std::string, double> standing_joint_overrides;

  // Pinocchio floating-base model:
  // q = [px, py, pz, qx, qy, qz, qw, joints...] (nq = 7 + nj)
  // v = [vx_local, vy_local, vz_local, wx_local, wy_local, wz_local, djoints...] (nv = 6 + nj)
  pinocchio::Model model;
  std::vector<std::string> actuated_joint_names;
  Eigen::VectorXd q_lower;
  Eigen::VectorXd q_upper;
  Eigen::VectorXd v_limit;
  Eigen::VectorXd tau_limit;

  // Precomputed reference configurations (cached once at load time, zero runtime map scans)
  Eigen::VectorXd cached_zero_standing_q;
  Eigen::VectorXd cached_neutral_standing_q;
  Eigen::VectorXd cached_tpose_q;

  // Automatically detected wrist rotational DoFs (between elbow and wrist)
  int left_wrist_rot_dofs = 0;
  int right_wrist_rot_dofs = 0;
  bool track_wrist_orientation() const {
    return left_wrist_rot_dofs >= kMinWristOrientationDofs &&
           right_wrist_rot_dofs >= kMinWristOrientationDofs;
  }
  int num_end_effectors() const {
    return track_wrist_orientation() ? kFullBodyEndEffectors : kAnkleOnlyEndEffectors;
  }

  FootSupportBox left_foot_box;
  FootSupportBox right_foot_box;
  pinocchio::FrameIndex left_sole_frame = 0;
  pinocchio::FrameIndex right_sole_frame = 0;

  std::vector<CollisionLinkPair> collision_pairs;

  pinocchio::FrameIndex require_frame(const std::string& link_name) const;
  const Eigen::VectorXd& zero_standing_q() const { return cached_zero_standing_q; }
  const Eigen::VectorXd& neutral_standing_q() const { return cached_neutral_standing_q; }
  const Eigen::VectorXd& tpose_q() const { return cached_tpose_q; }

  // Convert between HT-MR convention [px,py,pz, qw,qx,qy,qz, joints...] and
  // Pinocchio convention [px,py,pz, qx,qy,qz,qw, joints...].
  Eigen::VectorXd to_htmr_q(const Eigen::VectorXd& q_pin) const;
  void write_htmr_q_row(const Eigen::VectorXd& q_pin, Eigen::MatrixXd& dst, Eigen::Index row) const;
  Eigen::VectorXd from_htmr_q(const Eigen::VectorXd& q_htmr) const;
  void validate() const;
};

struct SparkRoots {
  std::filesystem::path package_root;
  std::filesystem::path config_dir;
  std::filesystem::path assets_dir;
};

// Pure-virtual robot provider & factory registry (Rule 2):
// Decouples entity lookup/construction from algorithm core so real JSON-configured robots
// and synthetic/mock test robots share the exact same contract.
class RobotProvider {
 public:
  virtual ~RobotProvider() = default;
  virtual bool supports(std::string_view name_or_alias, const SparkRoots& roots) const = 0;
  virtual RobotSpec load(std::string_view name_or_alias, const SparkRoots& roots) const = 0;
};

class RobotRegistry {
 public:
  using FactoryFn = std::function<RobotSpec(const SparkRoots&)>;

  RobotRegistry();

  void register_alias(std::string alias, std::string canonical_name);
  void register_factory(std::string canonical_name, FactoryFn factory);
  std::string resolve_canonical_name(std::string_view robot_or_alias) const;
  RobotSpec load(std::string_view robot_or_config,
                 const std::filesystem::path& repo_root = {}) const;

  static const RobotRegistry& default_registry();

 private:
  std::vector<std::pair<std::string, std::string>> aliases_;
  std::vector<std::pair<std::string, FactoryFn>> factories_;
};

SparkRoots resolve_spark_roots(const std::filesystem::path& repo_root = {});
std::string canonical_robot_name(const std::string& robot_or_alias);
RobotSpec load_robot_spec(const std::string& robot_or_config,
                          const std::filesystem::path& repo_root = {});

}  // namespace htmr::spark
