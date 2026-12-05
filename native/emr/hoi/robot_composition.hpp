#pragma once
#include "object_stage.hpp"
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr::hoi {
struct CombinedHoiRobot {
  std::string name, body_name, hand_name, urdf;
  umr::Value humanoid;
  std::array<Pose, 2> mounts;
  std::array<std::string, 2> mount_parents;
  std::array<std::string, 2> palm_links;
  std::array<std::vector<std::string>, 2> hand_joints;
  Mat3 hand_mirror;
};
// Original robots.hoi_robot composition: strip geometry, drop replaced links,
// reflect/rename the left hand, and retain body/right/left joint ordering.
CombinedHoiRobot compose_hoi_robot(const std::filesystem::path &hoi_config,
                                   const std::filesystem::path &config_root,
                                   const std::filesystem::path &assets_root);
struct HoiRobotCache {
  std::filesystem::path urdf, config;
};
// Explicit caller-selected native cache, usable by LocomotionRunner. No Python.
HoiRobotCache
write_hoi_robot_cache(const CombinedHoiRobot &,
                      const std::filesystem::path &cache_directory);
} // namespace htmr::emr::hoi
