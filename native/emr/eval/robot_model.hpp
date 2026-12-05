#pragma once
#include <Eigen/Core>
#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <set>
struct mjModel_;
struct mjData_;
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
             const std::string &robot,
             const std::string &geometry_override = "");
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
  std::map<std::string, Matrix> zero_pose_body_positions();
  // Borrowed access: references live until this RobotModel is destroyed/moved.
  // Mutating data/setting a pose requires exclusive use of this instance.
  const mjModel_ &mj_model() const;
  mjData_ &mj_data();
  void set_qpos(const Eigen::Ref<const Eigen::VectorXd> &q);
  const std::set<int> &evaluation_geoms() const;
  const std::vector<int> &visual_geoms() const;
  const std::set<int> &floor_geoms() const;
  const std::set<std::pair<int,int>> &excluded_body_pairs() const;
  std::array<int,2> foot_bodies() const;
  std::set<int> foot_geoms() const;
  int root_body() const;
  std::string head_mesh_name() const;
  std::vector<SolePoint> geometry_points(int geom) const;


private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace htmr::emr::eval
