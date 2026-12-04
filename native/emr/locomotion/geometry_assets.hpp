#pragma once
#include "configure.hpp"
#include <filesystem>
namespace htmr::emr {
ResolvedEngineGeometry resolve_geometry_assets(const RobotKinematics&,const umr::Value& normalized_config,const umr::Value&robot_config,const std::filesystem::path&config_root);
}
