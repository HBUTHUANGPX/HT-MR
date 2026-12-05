#pragma once
#include "motion_setup.hpp"
#include "geometry_assets.hpp"
namespace htmr::emr {
TrajectoryResult retarget_human(const HumanMotion&,const RobotKinematics&,const umr::Value&normalized,const umr::Value&robot,const ResolvedEngineGeometry&);
TrajectoryResult retarget_prepared(const std::vector<EngineFrame>&,const RobotKinematics&,const EngineSettings&,int root_index,const umr::Value&normalized);
}
