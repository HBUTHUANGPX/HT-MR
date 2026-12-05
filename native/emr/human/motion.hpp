#pragma once
#include "body.hpp"
#include <filesystem>
namespace htmr::emr {
// Dispatch by the NPZ identity_model_type key, as in the original EMR loader.
HumanMotion load_motion_npz(const std::filesystem::path&,const std::filesystem::path& model_root={},const std::filesystem::path& data_root={},const std::filesystem::path& repository_root={});
}
