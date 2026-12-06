#pragma once
#include <ATen/ATen.h>
#include <cstdint>
#include <string>
#include <vector>
namespace htmr::emr::data {
struct KimodoSkeleton {
  std::vector<std::string> names;
  std::vector<int64_t> parents;
  at::Tensor orient; // [77,3,3], CPU float64 global BONES rest-pose offsets
};
KimodoSkeleton kimodo_skeleton();
// Standard T-pose rest joints in meters, local standard-pose rotations, Y up.
// Returns Kimodo-style centimeter BVH (Root wrapper, ZYX channels, no End Sites).
std::string soma_bvh_text(at::Tensor rest_joints, at::Tensor local,
                          at::Tensor transl, double fps);
} // namespace htmr::emr::data
