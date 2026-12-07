#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <map>
#include <string>
#include <vector>

#include "spark/contracts/skeleton.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

// SPARK Sec. III-A: Human URDF constructed in aligned frame A.
struct HumanUrdfModel {
  std::string name = "spark_human";
  std::vector<std::string> link_names;
  std::vector<int> parents;

  // Aligned frame A orientation in rest world W: R_{W A}
  Eigen::Matrix3d R_WA = Eigen::Matrix3d::Identity();

  // Per-bone relative rotation from bone frame B_i to URDF link frame L_i (Eq. 3):
  // R_{B_i L_i} = R_{W B_i}[r]^T R_{W A}
  std::vector<Eigen::Matrix3d> R_BL;

  // Local rest-pose parent-to-child translation in L_{parent} == A (Eq. 1):
  // p_{L_p L_c}[r]
  std::vector<Eigen::Vector3d> local_translations;

  // Root scaling factor s_root in Eq. (2a) & (7), plus ground-reference shift
  double s_root = 1.0;
  double human_ground_ref_z = 0.0;
  double robot_ground_ref_z = 0.0;

  // End-effector orientation offsets R_{L_ee R_ee} for tracking robot EE frames
  std::map<std::string, Eigen::Matrix3d> ee_rot_offsets;
  std::map<std::string, Eigen::Vector3d> ee_pos_offsets;

  int link_index(const std::string& lname) const;
  std::vector<Eigen::Vector3d> rest_link_positions_in_A() const;
  std::string to_urdf_xml() const;
};

// SPARK Sec. III-A Eq. (2): Human generalized coordinates at timestep k.
struct HumanGeneralizedFrame {
  Eigen::Vector3d root_pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond root_quat = Eigen::Quaterniond::Identity();
  // Precomputed SO(3) matrix of root_quat (eliminates hot-path Quaternion::toRotationMatrix)
  Eigen::Matrix3d root_rot = Eigen::Matrix3d::Identity();
  // Per non-root joint: both exact SO(3) matrix and ZYX Euler angles (Eq. 2c)
  std::vector<Eigen::Matrix3d> joint_rotations;
  std::vector<Eigen::Vector3d> joint_euler_zyx;
};

struct CalibrationSummary {
  double s_root = 1.0;
  double left_upper_arm_scale = 1.0;
  double left_forearm_scale = 1.0;
  double right_upper_arm_scale = 1.0;
  double right_forearm_scale = 1.0;
  Eigen::Matrix3d A_waist_left_shoulder = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d A_waist_right_shoulder = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d A_waist_left_hip = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d A_waist_right_hip = Eigen::Matrix3d::Identity();
  int num_end_effectors = kAnkleOnlyEndEffectors;
  bool wrist_orientation_enabled = false;
};

struct KeyframeTarget {
  std::string role;
  std::string robot_link;
  pinocchio::FrameIndex robot_frame = 0;
  bool track_orientation = false;
  // Length T trajectories
  std::vector<Eigen::Vector3d> positions;
  std::vector<Eigen::Matrix3d> rotations;
  std::vector<Eigen::Vector3d> linear_velocities;
  std::vector<Eigen::Vector3d> angular_velocities;
};

struct CalibratedReference {
  HumanUrdfModel raw_human_urdf;
  HumanUrdfModel calibrated_human_urdf;
  CalibrationSummary summary;
  std::vector<HumanGeneralizedFrame> q_human;
  std::vector<KeyframeTarget> targets;
  double fps = 30.0;
};

// Sec. III-A: Build uncalibrated Human URDF & generalized coordinates
HumanUrdfModel build_human_urdf(const SkeletonSequence& seq);
std::vector<HumanGeneralizedFrame> extract_human_generalized_coords(const SkeletonSequence& seq,
                                                                    const HumanUrdfModel& urdf);

// Replay q_human[k] on any HumanUrdfModel (raw or calibrated):
// returns T * nlinks link poses (p_{W L_i}[k], R_{W L_i}[k]).
void replay_human_urdf(const HumanUrdfModel& urdf,
                       const std::vector<HumanGeneralizedFrame>& q_human,
                       std::vector<Eigen::Vector3d>& link_positions,
                       std::vector<Eigen::Matrix3d>& link_rotations);

// Sec. III-B: Full 5-group geometric calibration to target RobotSpec
CalibratedReference build_calibrated_reference(const SkeletonSequence& seq, const RobotSpec& robot,
                                               bool enable_calibration = true);

}  // namespace htmr::spark
