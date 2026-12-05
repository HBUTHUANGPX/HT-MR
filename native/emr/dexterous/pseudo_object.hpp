#pragma once
#include "human_preparation.hpp"

namespace htmr::emr {
struct HandPseudoObjectOptions {
  int k = 0, min_points = 4;
  double min_inradius = .003; // metres; SolverConfig's mm value / 1000
  bool plane_buckets = false; // original solver: otherwise multiples of 64
};
// Optional original LocalPseudoObject diagnostics, in first-use hull order.
struct HandPseudoObjectTrace {
  std::vector<int> frame_hull;
  std::vector<std::array<int, 2>> frame_range;
  std::vector<bool> widened;
  std::vector<int> num_points;
  std::vector<double> inradii;
  std::vector<std::vector<DexterousHandPlane>> local_planes;
  std::vector<HandPoints> vertices;
};
// Original LocalPseudoObject.from_anchors + solver's padded object_data.
// Reconstruct W^H from keypoints (no side-sign correction), retain every hull
// plane, and use the original Qhull/HiGHS and NumPy BLAS numerical profile.
// No robot geometry, target preparation, cost/controller, or postprocessing.
std::vector<DexterousHandFrame> prepare_hand_pseudo_object(
    const PreparedHumanHand &, const HandAnchors &,
    const HandPseudoObjectOptions & = {}, HandPseudoObjectTrace * = nullptr);
} // namespace htmr::emr
