#pragma once
#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace htmr::emr::eval {
using Matrix = Eigen::MatrixXd;
struct SolePoint {
  Eigen::Vector3d local;
  double radius;
  int geom;
};
struct GeometryTrajectory {
  // [side][frame], each P x 3; shorter feet are NaN-padded to the same P.
  std::array<std::vector<Matrix>, 2> foot_points;
  std::array<Eigen::VectorXd, 2> foot_radius;
  Eigen::VectorXd floor_pen_body, self_pen;
  std::map<std::pair<std::string, std::string>, int> self_pairs;
  // Python dict insertion order: sorted pairs per frame, first occurrence only.
  std::vector<std::pair<std::string, std::string>> self_pair_order;
};
struct RobotTrajectory {
  std::map<std::string, Matrix> keypoints;
  std::vector<Eigen::Matrix3d> pelvis_rot;
  GeometryTrajectory evaluation, bench;
};
// Stateful MuJoCo evaluation; separate instances are needed for concurrent
// runs.
class RobotModel {
public:
  RobotModel(const std::filesystem::path &config_root,
             const std::filesystem::path &assets_root,
             const std::string &robot);
  ~RobotModel();
  RobotModel(RobotModel &&) noexcept;
  RobotModel &operator=(RobotModel &&) noexcept;
  RobotModel(const RobotModel &) = delete;
  RobotModel &operator=(const RobotModel &) = delete;

  std::vector<std::string> joint_names;
  Matrix limits;
  Eigen::VectorXd vel_limits;
  // q: T x (7+n), root xyz, quaternion wxyz, joints in joint_names order.
  RobotTrajectory run(const Matrix &q);
  std::map<std::string, Matrix> zero_pose_keypoints();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace htmr::emr::eval
