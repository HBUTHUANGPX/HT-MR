#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstddef>
#include <string>
#include <vector>

namespace htmr::spark {

enum class ContactPhase : int {
  Swing = 0,
  FirstContact = 1,
  Stance = 2,
};

struct FootContactSchedule {
  std::vector<ContactPhase> left;
  std::vector<ContactPhase> right;
};

struct HumanKeyframes {
  std::string waist;
  std::string torso;
  std::string left_hip;
  std::string left_knee;
  std::string left_ankle;
  std::string left_foot;
  std::string right_hip;
  std::string right_knee;
  std::string right_ankle;
  std::string right_foot;
  std::string left_shoulder;
  std::string left_elbow;
  std::string left_wrist;
  std::string right_shoulder;
  std::string right_elbow;
  std::string right_wrist;
};

struct SkeletonSequence {
  std::string format;  // "smplx", "soma", or "bvh"
  double fps = 30.0;
  double floor_z = 0.0;
  std::vector<std::string> bone_names;
  std::vector<int> parents;

  // Standing rest pose in right-handed Z-up world frame W:
  // rest_positions[i] = p_{W B_i}[r], rest_rotations[i] = R_{W B_i}[r]
  std::vector<Eigen::Vector3d> rest_positions;
  std::vector<Eigen::Matrix3d> rest_rotations;
  Eigen::Vector3d rest_up = Eigen::Vector3d::UnitZ();
  double rest_sole_z = 0.0;

  // Trajectory: T * nbones in Z-up world frame W
  std::size_t num_frames = 0;
  std::vector<Eigen::Vector3d> positions;
  std::vector<Eigen::Matrix3d> rotations;

  HumanKeyframes roles;
  FootContactSchedule contacts;

  int bone_index(const std::string& name) const;
  const Eigen::Vector3d& pos(std::size_t frame, int bone) const {
    return positions[frame * bone_names.size() + static_cast<std::size_t>(bone)];
  }
  const Eigen::Matrix3d& rot(std::size_t frame, int bone) const {
    return rotations[frame * bone_names.size() + static_cast<std::size_t>(bone)];
  }
  SkeletonSequence slice(std::size_t start, std::size_t count) const;
  SkeletonSequence subsample(std::size_t stride) const;
};

struct ContactDetectionConfig {
  double height_thresh_m = 0.048;
  double speed_thresh_mps = 0.38;
  double grounded_support_height_m = 0.065;
  double floor_percentile = 0.05;

  void validate() const;
};

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq,
                                         const ContactDetectionConfig& cfg = {});

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq, double height_thresh,
                                         double speed_thresh);

}  // namespace htmr::spark
