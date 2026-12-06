#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <vector>
#include <unordered_map>
#include <memory>
namespace htmr::emr {
// Frax quaternion-base convention: q=[world xyz,wxyz,actuated];
// v=[world linear,body angular,actuated]. All returned Jacobians are world-frame.
struct RobotJoint {
  std::string name, parent, child;
  Eigen::Matrix4d origin=Eigen::Matrix4d::Identity();
  Eigen::Vector3d axis=Eigen::Vector3d::UnitX();
  enum Type { Fixed, Revolute, Prismatic } type=Fixed;
  int actuator=-1;
  double lower=0, upper=0, velocity=0;
  // Resolved affine map to the independent actuator. Empty source means an
  // independent/fixed joint; chains are flattened once when loading the URDF.
  std::string mimic_source;
  double multiplier=1, offset=0;
  int expanded_actuator=-1;
  bool is_mimic() const { return !mimic_source.empty(); }
  // Argument contains independent joint coordinates only (no floating base).
  double coordinate(const Eigen::Ref<const Eigen::VectorXd>& actuated) const;
};
struct LinkTransforms {
  std::vector<Eigen::Matrix4d> values;
  std::shared_ptr<const std::unordered_map<std::string,int>> ids;
  const Eigen::Matrix4d& at(const std::string& name) const { return values.at(ids->at(name)); }
  Eigen::Matrix4d& at(const std::string& name) { return values.at(ids->at(name)); }
  Eigen::Matrix4d& operator[](const std::string& name) { return at(name); }
  size_t count(const std::string& name) const { return ids->count(name); }
  bool contains(const std::string& name) const { return ids->contains(name); }
};
struct RobotPose {
  LinkTransforms links;
  mutable std::vector<Eigen::MatrixXd> origin_jacobians;
  std::vector<Eigen::Matrix4d> joints;
  Eigen::Matrix3d root_rotation;
  Eigen::Vector3d root_position;
};
// Separate original CPU dot contexts; existing consumers retain LegacyFused.
enum class FkArithmeticProfile { LegacyFused, StandaloneUnfused };
class RobotKinematics {
public:
  static RobotKinematics from_urdf(const std::string&,const std::vector<std::string>& joint_order,
    FkArithmeticProfile profile=FkArithmeticProfile::LegacyFused);
  int nv() const { return 6+static_cast<int>(joint_order_.size()); }
  int nq() const { return nv()+1; }
  void initialize_pose(RobotPose& p) const { p.links.ids=pose_link_ids_;p.links.values.resize(link_ids_.size());p.origin_jacobians.resize(link_ids_.size()*2); }
  RobotPose forward(const Eigen::VectorXd&) const;
  // Supplied wxyz quaternion is already normalized for this FK consumer.
  // Used when whole-graph integration fuses the normalization denominators.
  RobotPose forward_with_root_quaternion(const Eigen::VectorXd&,const Eigen::Vector4d&) const;
  // Original 1024-frame sanity context uses an unfused runtime dot for local
  // joint transforms; diagnostics also propagate nonfinite configurations.
  RobotPose forward_sanity(const Eigen::VectorXd&) const;
  Eigen::MatrixXd jacobian(const RobotPose&,const std::string& link,const Eigen::Vector3d& local_point=Eigen::Vector3d::Zero()) const;
  Eigen::Matrix4d frame(const RobotPose&,const std::string&,const Eigen::Matrix4d& local=Eigen::Matrix4d::Identity()) const;
  Eigen::Vector3d point_position(const RobotPose&,const std::string& link,const Eigen::Vector3d& local) const;
  int link_id(const std::string& name) const { return link_ids_.at(name); }
  Eigen::MatrixXd jacobian(const RobotPose&,int,const Eigen::Vector3d& local_point=Eigen::Vector3d::Zero()) const;
  Eigen::Matrix4d frame(const RobotPose&,int,const Eigen::Matrix4d& local=Eigen::Matrix4d::Identity()) const;
  Eigen::Vector3d point_position(const RobotPose&,int,const Eigen::Vector3d&) const;
  Eigen::VectorXd lower_limits() const;
  Eigen::VectorXd upper_limits() const;
  Eigen::VectorXd velocity_limits() const;
  const std::string& root_link() const { return root_; }
  const std::vector<RobotJoint>& joints() const { return joints_; }
  const std::vector<std::string>& joint_order() const { return joint_order_; }
  bool has_mimic() const { return has_mimic_; }
private:
  Eigen::MatrixXd jacobian_impl(const RobotPose&,int,const Eigen::Vector3d&,bool expanded) const;
  RobotPose forward_impl(const Eigen::VectorXd&,bool sanity,const Eigen::Vector4d* root_quaternion=nullptr) const;
  FkArithmeticProfile arithmetic_profile_=FkArithmeticProfile::LegacyFused;
  std::string root_;
  std::unordered_map<std::string,int> link_ids_;
  std::shared_ptr<const std::unordered_map<std::string,int>> pose_link_ids_;
  std::vector<int> parent_joint_, joint_parent_ids_, joint_child_ids_, fk_parent_ids_;
  std::vector<unsigned char> is_ancestor_;
  std::vector<std::string> joint_order_;
  std::vector<RobotJoint> joints_;
  std::unordered_map<std::string,size_t> child_joint_;
  // Original frax folds fixed mounts at parse time before runtime FK. Keep
  // physical joints/links intact for callers and cache only the FK operands.
  std::vector<std::string> fk_parents_;
  std::vector<Eigen::Matrix4d> fk_origins_;
  bool has_mimic_=false;
  int expanded_dofs_=0;
  Eigen::VectorXd lower_,upper_,velocity_;
  Eigen::MatrixXd reduction_;
};
}
