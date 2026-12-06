#pragma once
#include "point_floor.hpp"
#include "robot.hpp"
namespace htmr::emr {
struct FloorSphere {std::string link;Eigen::Vector3d center;double radius;int link_id=-1;};
ConstraintRows sphere_floor(const RobotKinematics&,const RobotPose&,const std::vector<FloorSphere>&,int max_rows=-1,double gain=10.,double penalty=1e6,double margin=0.);
}
