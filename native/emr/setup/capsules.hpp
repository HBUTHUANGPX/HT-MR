#pragma once
#include "common.hpp"
#include <array>
#include <set>
namespace htmr::emr::setup::capsule_detail {
using Capsules = std::vector<CapsulePart>;
using CapsuleMap = std::map<std::string, Capsules>;
std::array<int, 7> simplex_order(const std::array<double, 7> &);
double point_distance(const Vec3 &, const Vec3 &, const Vec3 &);
double segment_distance(const Vec3 &, const Vec3 &, const Vec3 &, const Vec3 &,
                        double eps = 1e-12);
double volume(const CapsulePart &);
Vec3 principal_axis(const Points &, int axis);
CapsulePart fit_capsule(const Points &);
Points surface_sample(const std::vector<Part> &, double n_per_area = 2e5);
Capsules split_two(const Points &, const Points &, int axis);
std::pair<Capsules, Json> fit_link(const std::vector<Part> &,
                                   bool force_two = false,
                                   const std::vector<int> &axes = {0},
                                   double shrink = 0, double two_ratio = .8);
std::pair<Json, Json>
false_contact_pairs(const mjModel &, mjData &, const std::set<int> &,
                    const CapsuleMap &,
                    const std::vector<std::pair<std::string, std::string>> &,
                    int samples, int max_tree_distance, uint64_t seed = 0);
std::pair<Json, Json>
false_contact_pairs(Context &, const CapsuleMap &,
                    const std::vector<std::pair<std::string, std::string>> &,
                    int samples, int max_tree_distance, uint64_t seed = 0);
} // namespace htmr::emr::setup::capsule_detail
