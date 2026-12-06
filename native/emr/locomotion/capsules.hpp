#pragma once
#include "robot.hpp"
#include "joint_limits.hpp"
#include <array>
#include <vector>
namespace htmr::emr {
struct Capsule { std::string link; Eigen::Vector3d p0,p1; double radius; int link_id=-1; };
struct CapsulePair { int a,b; double margin; };
Eigen::VectorXd capsule_clearances(const RobotKinematics&,const RobotPose&,const std::vector<Capsule>&,const std::vector<CapsulePair>&,bool whole_activity=false);
struct CapsuleRows { ConstraintRows rows; Eigen::VectorXd clearance; std::vector<int> selected; };
// Original standalone _qp and whole OfflineRetargeter are distinct compiler
// contracts. WholeOfflineSelected32 is proven only for Linux x86_64 top_k=32.
enum class CapsuleNormalContext { Standalone, WholeOfflineSelected32 };
CapsuleRows capsule_rows(const RobotKinematics&,const RobotPose&,const std::vector<Capsule>&,const std::vector<CapsulePair>&,int max_rows,double gain,double penalty);
CapsuleRows capsule_rows(const RobotKinematics&,const RobotPose&,const std::vector<Capsule>&,const std::vector<CapsulePair>&,int max_rows,double gain,double penalty,CapsuleNormalContext);
namespace detail {
// Fixed shape prevents applying the observed vector kernel to unproved tails.
using SelectedCapsulePoints32 = std::array<Eigen::Vector3d,32>;
std::array<double,32> whole_offline_capsule_lengths32(const SelectedCapsulePoints32&,const SelectedCapsulePoints32&);
}
}
