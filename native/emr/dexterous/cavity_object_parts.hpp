#pragma once
#include "object_parts.hpp"
#include "surface_preparation.hpp"
namespace htmr::emr {
struct HandCavityPartsOptions {
 double min_depth_m=0;
 int max_planes=32,max_parts=8,step=2;
 // Original pipeline skips articulated objects. Explicit extension only.
 bool articulated=false,allow_articulated=false;
};
struct HandCavityPartsReport {
 double min_depth_mm=0,covered=0;
 size_t parts=0,dropped_pieces=0;
};
struct HandCavityParts {
 std::vector<HandPoints> parts;
 HandCavityPartsReport report;
};
// Original cavity_plug_parts: already hand-free solid; no CoACD on voxel data.
HandCavityParts prepare_hand_cavity_parts(const HandCavitySolid&,
                                         const HandCavityPartsOptions& = {});
// Compose already-convex raw parts with plugs; no CoACD invocation. This also
// exposes a deterministic stage contract for callers retaining a decomposition.
std::vector<DexterousHandFrame> prepare_hand_convex_parts_with_cavities(
 const std::vector<HandObjectConvexBody>&,size_t frames,
 const std::vector<HandPoints>& human_vertices,
 const std::vector<std::optional<HandCavitySolid>>& solids,
 const HandObjectPartsOptions& = {},const HandCavityPartsOptions& = {},
 HandObjectPartsTrace* trace=nullptr,
 std::vector<HandCavityPartsReport>* reports=nullptr);
// Optional solids align with raw bodies; empty means no cavity preparation.
// CoACD runs once per raw body. Convex plugs inherit that body's poses.
std::vector<DexterousHandFrame> prepare_hand_object_parts_with_cavities(
 const std::vector<HandObjectBody>&,size_t frames,
 const std::vector<HandPoints>& human_vertices,
 const std::vector<std::optional<HandCavitySolid>>& solids,
 const HandObjectPartsOptions& = {},const HandCavityPartsOptions& = {},
 HandObjectPartsTrace* trace=nullptr,
 std::vector<HandCavityPartsReport>* reports=nullptr);
}
