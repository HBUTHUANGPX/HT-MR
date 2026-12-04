#pragma once
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr {
using ConfigValue = umr::Value;
ConfigValue apply_joint_map(ConfigValue, const ConfigValue&);
ConfigValue resolve_config_dict(ConfigValue, const std::filesystem::path& config_root, int depth=0);
// Produces the same field names as dataclasses.asdict(LocomotionConfig).
ConfigValue locomotion_config(const ConfigValue&, const std::string& relative_path="");
ConfigValue load_locomotion_config(const std::filesystem::path&, const std::filesystem::path& config_root);
}
