#pragma once
#include "trajectory.hpp"
#include "frame_task.hpp"
#include "capsules.hpp"
#include "link_floor.hpp"
#include "no_slip.hpp"
#include "targets.hpp"
#include "sphere_floor.hpp"
#include "sphere_collision.hpp"


namespace htmr::emr {
struct EngineFrame {
 std::vector<HumanPose> targets;
 Eigen::VectorXd contact;
 std::optional<Eigen::Vector3d> root_velocity;
};
struct EngineTrack {std::string link;double position_weight=1.,rotation_weight=1.;int link_id=-1;};
struct EngineFoot {std::string link;Eigen::Vector3d point;int foot;int link_id=-1;};
enum class EngineProfile { Standalone, WholeOfflineLinuxX64 };
struct EngineSettings {
 std::vector<EngineTrack> tracks;
 Eigen::VectorXd lower,upper,velocity,regularization;
 double gain=30.,limit_gain=10.;
 std::vector<FloorSphere> floor_spheres; int sphere_rows=-1;
 std::vector<FloorSphere> expanded_floor_points;
 std::vector<LinkFloorPoints> floor_points; int point_rows=-1;

 std::vector<LinkFloorPoints> body_points;
 int body_rows=4;double floor_gain=10.,floor_penalty=1e6,floor_margin=0.;
 std::vector<Capsule> capsules;std::vector<CapsulePair> capsule_pairs;
 SphereCollisionGeometry sphere_collision;
 bool collision_links=false;
 int collision_pairs_per_link=1,collision_multi_links=-1;
 int collision_rows=-1;double collision_gain=30.,collision_penalty=1e6;
 std::vector<EngineFoot> feet;NoSlipOptions no_slip;
 CapsuleNormalContext capsule_normal_context=CapsuleNormalContext::Standalone;
 ViolationCostContext violation_cost_context=ViolationCostContext::Standalone;
 EngineProfile profile=EngineProfile::Standalone;
 TrajectoryOptions trajectory;
 bool fast=false;
};
// Internal integration boundary: targets have already undergone original human
// preprocessing. This is not a raw-motion frontend or complete EMR workflow.
Linearization linearize_frame(const RobotKinematics&,const Eigen::VectorXd&,const EngineFrame&,const EngineSettings&);
Linearization linearize_frame(const RobotKinematics&,const Eigen::VectorXd&,const EngineFrame&,const EngineSettings&,const std::optional<Eigen::Vector4d>&fk_quaternion);
TrajectoryResult retarget_target_frames(const RobotKinematics&,const Eigen::VectorXd& initial,const std::vector<EngineFrame>&,const EngineSettings&,const Activity& = {});
}
