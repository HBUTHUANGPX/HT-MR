#pragma once
#include "contact_sources.hpp"
#include "umr/coacd.hpp"
namespace htmr::emr {
struct ReducedHandObjectPart {
  std::vector<DexterousHandPlane> planes;
  HandPoints hull_vertices;
  double reduction_error=0;
};
// Original reduced_part_planes: sorted unique vertices, Qhull facet order,
// greedy coplanar merge and farthest-normal/halfspace reduction. A degenerate
// hull is an error. For max_planes < 8 the original helper can return more
// planes than requested; the frame constructor rejects that padding overflow.
ReducedHandObjectPart reduce_hand_object_part(const HandPoints&,int max_planes);
struct HandObjectPartsOptions {
  int max_planes=32;
  std::optional<double> near_hand_m=.02;
  // Match the pinned Python CoACD entry point defaults explicitly.
  umr::CoacdOptions decomposition=[] {umr::CoacdOptions o;o.preprocess_resolution=30;o.mcts_iterations=150;return o;}();
};
struct HandObjectPartsTrace {
  std::vector<std::vector<HandPoints>> decomposed_vertices; // body, raw part
  std::vector<int> body_ids,part_ids; // retained part -> body / flattened raw part
  std::vector<ReducedHandObjectPart> reduced;
  std::vector<std::vector<double>> plane_widths; // padded with infinity
  HandPoints part_centers;
  std::vector<double> part_radii;
};
struct HandObjectConvexBody {
  std::vector<HandPoints> parts;
  std::vector<Eigen::Matrix4d> poses;
};
// Already-convex link surfaces / cavity plugs: no CoACD pass. Same frame and
// multi-body semantics as the raw-mesh entry point below.
std::vector<DexterousHandFrame> prepare_hand_convex_parts(
    const std::vector<HandObjectConvexBody>& bodies,size_t frames,
    const std::vector<HandPoints>& human_vertices={},
    const HandObjectPartsOptions& options={},HandObjectPartsTrace* trace=nullptr);
// Raw triangle meshes -> native CoACD -> original ConvexPartsObject.from_bodies
// outputs. Empty poses mean a world-fixed mesh; otherwise one pose per frame.
// Empty human_vertices disables near-hand selection, as in the original.
// Every returned frame contains planes, part mask, sphere and has_object only;
// the caller merges these fields into its existing prepared hand targets.
std::vector<DexterousHandFrame> prepare_hand_object_parts(
    const std::vector<HandObjectBody>& bodies,size_t frames,
    const std::vector<HandPoints>& human_vertices={},
    const HandObjectPartsOptions& options={},HandObjectPartsTrace* trace=nullptr);
} // namespace htmr::emr
