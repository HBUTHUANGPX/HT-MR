#pragma once
#include "robot_composition.hpp"
#include "object_trajectory.hpp"
namespace htmr::emr::hoi {
// Validates names against the original full defaults schema, then resolves
// robot-specific hand/body defaults without altering the supplied JSON files.
umr::Value load_hoi_pipeline_config(const std::filesystem::path& config_root,
 const CombinedHoiRobot&,const umr::Value& overrides=umr::Value::object());
ObjectTrajectoryOptions hoi_object_options(const umr::Value&);
}
