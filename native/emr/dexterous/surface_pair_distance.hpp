#pragma once
#include <Eigen/Core>
#include <cmath>
#include <cstddef>
namespace htmr::emr::surface_detail {
// Original CPU scan emits eight capsule distances per vector iteration.
// The scalar remainder contracts its squared norm in y,x,z order.
inline double surface_pair_distance(const Eigen::Vector3d& d, std::size_t index,
                                    std::size_t count) {
  const double squared = index >= count / 8 * 8
      ? std::fma(d[2], d[2], std::fma(d[0], d[0], d[1] * d[1]))
      : (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
  return std::sqrt(squared + 1e-30);
}
}
