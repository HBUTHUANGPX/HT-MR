#pragma once
#include "robot.hpp"
#include "joint_limits.hpp"
#include <vector>
namespace htmr::emr {
struct Capsule { std::string link; Eigen::Vector3d p0,p1; double radius; };
struct CapsulePair { int a,b; double margin; };
struct CapsuleRows { ConstraintRows rows; Eigen::VectorXd clearance; std::vector<int> selected; };
CapsuleRows capsule_rows(const RobotKinematics&,const RobotPose&,const std::vector<Capsule>&,const std::vector<CapsulePair>&,int max_rows,double gain,double penalty);
}
