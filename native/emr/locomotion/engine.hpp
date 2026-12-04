#pragma once
#include "trajectory.hpp"
#include "frame_task.hpp"
#include "capsules.hpp"
#include "link_floor.hpp"
#include "no_slip.hpp"
#include "targets.hpp"
#include "sphere_floor.hpp"


namespace htmr::emr {
struct EngineFrame {
 std::vector<HumanPose> targets;
 Eigen::VectorXd contact;
 std::optional<Eigen::Vector3d> root_velocity;
};
struct EngineTrack {std::string link;double position_weight=1.,rotation_weight=1.;};
struct EngineFoot {std::string link;Eigen::Vector3d point;int foot;};
struct EngineSettings {
 std::vector<EngineTrack> tracks;
 Eigen::VectorXd lower,upper,velocity,regularization;
 double gain=30.,limit_gain=10.;
 std::vector<FloorSphere> floor_spheres; int sphere_rows=-1;
 std::vector<LinkFloorPoints> floor_points; int point_rows=-1;

 std::vector<LinkFloorPoints> body_points;
 int body_rows=4;double floor_gain=10.,floor_penalty=1e6,floor_margin=0.;
 std::vector<Capsule> capsules;std::vector<CapsulePair> capsule_pairs;
 int collision_rows=-1;double collision_gain=30.,collision_penalty=1e6;
 std::vector<EngineFoot> feet;NoSlipOptions no_slip;
 TrajectoryOptions trajectory;
};
// Internal integration boundary: targets have already undergone original human
// preprocessing. This is not a raw-motion frontend or complete EMR workflow.
Linearization linearize_frame(const RobotKinematics&,const Eigen::VectorXd&,const EngineFrame&,const EngineSettings&);
TrajectoryResult retarget_target_frames(const RobotKinematics&,const Eigen::VectorXd& initial,const std::vector<EngineFrame>&,const EngineSettings&,const Activity& = {});
}
