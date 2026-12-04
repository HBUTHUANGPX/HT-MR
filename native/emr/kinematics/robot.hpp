#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <vector>
#include <unordered_map>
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
};
struct RobotPose {
  std::unordered_map<std::string,Eigen::Matrix4d> links;
  std::vector<Eigen::Matrix4d> joints;
  Eigen::Matrix3d root_rotation;
  Eigen::Vector3d root_position;
};
class RobotKinematics {
public:
  static RobotKinematics from_urdf(const std::string&,const std::vector<std::string>& joint_order);
  int nv() const { return 6+static_cast<int>(joint_order_.size()); }
  int nq() const { return nv()+1; }
  RobotPose forward(const Eigen::VectorXd&) const;
  Eigen::MatrixXd jacobian(const RobotPose&,const std::string& link,const Eigen::Vector3d& local_point=Eigen::Vector3d::Zero()) const;
  Eigen::Matrix4d frame(const RobotPose&,const std::string&,const Eigen::Matrix4d& local=Eigen::Matrix4d::Identity()) const;
  Eigen::VectorXd lower_limits() const;
  Eigen::VectorXd upper_limits() const;
  Eigen::VectorXd velocity_limits() const;
  const std::string& root_link() const { return root_; }
  const std::vector<RobotJoint>& joints() const { return joints_; }
private:
  std::string root_;
  std::vector<std::string> joint_order_;
  std::vector<RobotJoint> joints_;
  std::unordered_map<std::string,size_t> child_joint_;
};
}
