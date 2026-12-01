#pragma once
#include "umr/soma_reader.hpp"
#include <array>
namespace umr {
std::array<double, 9> soma_axis_rotation(char, double);
Array soma_global_transforms(const SomaRaw &, const std::vector<int32_t> &,
                             bool zero_fingers = false);
} // namespace umr
