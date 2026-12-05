#pragma once
#include "contact_preparation.hpp"
namespace htmr::emr {
struct HandObjectBody {
  HandMesh mesh;
  // Empty: mesh already world-fixed. Otherwise exactly one body-to-world per
  // frame.
  std::vector<Eigen::Matrix4d> poses;
  // Optional caller-supplied convex decomposition in this body's local frame.
  // Raw mesh remains the contact/surface source; these parts bypass CoACD.
  std::vector<HandPoints> convex_parts;
};
struct HandProximityResult {
  Eigen::MatrixXd signed_distance, weights;
  // True only when source solid_union's documented failure fallback was
  // required.
  bool solid_union_fallback = false;
};
HandMesh hand_contact_solid_union(const HandMesh &, bool *fallback = nullptr);
HandProximityResult hand_proximity_contact(const std::vector<HandPoints> &,
                                           const std::vector<HandObjectBody> &,
                                           double threshold = .010,
                                           std::optional<uint64_t> ray_retry_seed = {});
} // namespace htmr::emr
