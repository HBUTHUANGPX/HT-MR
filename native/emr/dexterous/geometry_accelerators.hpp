#pragma once
#include "production_geometry.hpp"
#include <cstdint>
#include <optional>

namespace htmr::emr {
struct HandObjectBody;
namespace certified {
// Null preserves legacy exact behavior. The checker installs callbacks only
// for a synchronous certified run. No primitive library links to evaluation.
struct Accelerators {
  Eigen::MatrixXd (*weights)(const std::vector<HandPoints> &,
                             const std::vector<HandObjectBody> &,
                             double) = nullptr;
  std::vector<bool> (*inside)(const HandPoints &, const HandMesh &) = nullptr;
  std::vector<double> (*penetration)(const std::vector<HandPoints> &,
                                     const HandObjectBody &,
                                     std::optional<uint64_t>) = nullptr;
};
inline thread_local const Accelerators *active_accelerators = nullptr;
} // namespace certified
} // namespace htmr::emr
