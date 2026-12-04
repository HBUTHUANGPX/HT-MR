#pragma once
#include "config.hpp"
namespace htmr::emr {
ConfigValue hand_config(const ConfigValue&);
ConfigValue load_hand_config(const std::filesystem::path&,const std::filesystem::path& config_root);
std::vector<std::string> semantic_links(const ConfigValue&);
ConfigValue pad_links_of(const ConfigValue&,const std::string&);
}
