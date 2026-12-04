#pragma once
#include "body.hpp"
#include <filesystem>
namespace htmr::emr {
const std::vector<std::string>& soma_joint_names();
const std::vector<int>& soma_parents();
HumanMotion load_prepared_soma_npz(const std::filesystem::path&, const std::filesystem::path& data_root={}, const std::filesystem::path& repository_root={});
}
