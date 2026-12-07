#pragma once
#include "../emr/human/body.hpp"
#include <Eigen/Core>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace htmr::spark {

enum class ContactPhase : int {
  Swing = 0,
  FirstContact = 1,
  Stance = 2,
};

struct FootContactSchedule {
  // Size T each
  std::vector<ContactPhase> left;
  std::vector<ContactPhase> right;
};

struct HumanKeyframes {
  std::string waist;
  std::string torso;
  std::string left_hip, left_knee, left_ankle, left_foot;
  std::string right_hip, right_knee, right_ankle, right_foot;
  std::string left_shoulder, left_elbow, left_wrist;
  std::string right_shoulder, right_elbow, right_wrist;
};

struct SkeletonSequence {
  std::string format;  // "smplx", "soma", or "bvh"
  double fps = 30.0;
  double floor_z = 0.0;
  std::vector<std::string> bone_names;
  std::vector<int> parents;

  // Standing rest pose in the rest frame R_W:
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

bool has_smplx_model(const std::filesystem::path& smplx_model_dir = {});

SkeletonSequence load_human_sequence(
    const std::filesystem::path& motion_path,
    const std::filesystem::path& smplx_model_dir = {},
    std::optional<std::size_t> max_frames = std::nullopt);

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq,
                                         double height_thresh = 0.045,
                                         double speed_thresh = 0.35);

void save_spark_npz(
    const std::filesystem::path& out_path,
    const std::string& robot_name,
    double fps,
    const std::vector<std::string>& joint_names,
    const Eigen::MatrixXd& qpos_htmr,
    const Eigen::MatrixXd* qvel = nullptr,
    const Eigen::MatrixXd* qacc = nullptr,
    const Eigen::MatrixXd* torques = nullptr,
    const Eigen::MatrixXd* wrenches = nullptr,
    const FootContactSchedule* contacts = nullptr);

}  // namespace htmr::spark
