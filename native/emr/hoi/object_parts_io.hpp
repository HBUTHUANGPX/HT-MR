#pragma once
#include "hand_grab.hpp"
namespace htmr::emr::hoi {
const umr::Value& hoi_parts_setting(const umr::Value&, const std::string& dataset, bool articulated);
void load_hoi_convex_parts(std::array<HandPairInput, 2>& scenes, const std::filesystem::path& root,
                           const std::string& object, const std::vector<std::string>& part_names);
} // namespace htmr::emr::hoi
