#pragma once
#include "umr/view_render.hpp"
namespace umr {
void run_viser_viewer(const std::filesystem::path &xml, const Array &qpos,
                      const Value &options, const Cache &overlays, double fps,
                      const std::filesystem::path &root, bool all_mode = false,
                      double all_distance = 0.);
}
