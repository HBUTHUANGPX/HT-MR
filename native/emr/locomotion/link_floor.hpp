#pragma once
#include "point_floor.hpp"
#include "robot.hpp"
namespace htmr::emr {
struct LinkFloorPoints {
  std::string link;
  std::vector<Eigen::Vector3d> points;
  int link_id=-1;
};
struct LinkFloorRows {
  ConstraintRows rows;
  std::vector<std::vector<int>> selected;
};
// Mirrors EMR LinkPointFloorConstraint: common row count across all links,
// stable first argmin, then link-major flattening.
LinkFloorRows link_point_floor(const RobotKinematics&, const RobotPose&,
  const std::vector<LinkFloorPoints>&, int rows_per_link=4,
  double gain=10., double penalty=1e6, double margin=0.);
}
