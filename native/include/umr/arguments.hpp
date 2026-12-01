#pragma once
#include "umr/config.hpp"
namespace umr {
Value parse_retarget_arguments(const std::vector<std::string> &,
                               const std::filesystem::path &root);
}
