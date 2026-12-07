#pragma once
#include "head_avoidance.hpp"
#include "emr/dexterous/hand_pipeline.hpp"
namespace htmr::emr::hoi {
std::vector<Points> hoi_head_object_pieces(const Points&, const std::vector<Points>&, bool open_cavity);
struct HoiObjectPieces {
 std::vector<std::vector<Points>> raw, pads;
 HeadObjectGeometry head;
};
// Actual raw triangle meshes, in ObjectClip part order. Never a whole-mesh
// convex-hull surrogate. Pad cavity depth is from the surface preset even when
// the floating hands use keypoints or fast (original surface default: 0 mm).
HoiObjectPieces prepare_hoi_object_pieces(const std::vector<HandObjectBody>&,
 bool open_cavity, bool prepare_pads, const HandPoints& hand_local,
 double surface_cavity_depth_mm=0, int max_planes=32,
 const std::optional<HandCavitySolid>& hand_free_solid=std::nullopt);
umr::Value hoi_hand_feasible_frames(const HandPipelineResult&, bool keypoints);
}
