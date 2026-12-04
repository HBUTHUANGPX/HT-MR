#pragma once
#include <array>
#include <vector>
#include <utility>
#include <cstddef>
namespace htmr::emr {
using Point3=std::array<double,3>;
std::vector<std::pair<std::size_t,std::size_t>> contact_intervals(const std::vector<bool>&,int min_frames=1);
std::vector<std::vector<double>> contact_weights(const std::vector<std::vector<bool>>&,int min_frames=3,int blend_frames=3,int ramp_in_frames=0);
std::vector<std::size_t> farthest_points(const std::vector<Point3>&,int k);
double chain_length(const std::vector<Point3>&);
}
