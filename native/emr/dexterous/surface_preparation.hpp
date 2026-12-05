#pragma once
#include "surface_polish.hpp"
namespace htmr::emr {
// Original geometry/cavity.FilledSolid, in body coordinates. The raster shell is
// retained for hand_free_solid and shared with the convex-plug consumer.
struct HandCavitySolid {
  Eigen::Vector3d origin;
  Eigen::Vector3i shape;
  double pitch=.001;
  std::vector<uint8_t> shell,filled;
  std::vector<float> depth;
  size_t solid_voxels=0,cavity_voxels=0;
};
struct HandCavityReport {
  bool cavity=false;
  size_t hand_points_in_air=0;
  double wall_distance_mm_max=0,pocket_cm3=0;
};
struct HandAnchorBandReport {
  bool applied=false;
  double max_depth_mm=0,min_depth_mm=-1,pull_mm=0,moved_frac=0,
         moved_mm_max=0,pulled_in_frac=0;
};
struct HandSurfacePreparation {
  HandAnchors anchors;
  HandSurfaceScene scene;
  // Non-cavity bodies have nullopt. Convex-plug construction consumes the same
  // hand-free solids, preventing a separate pocket or cavity interpretation.
  std::vector<std::optional<HandCavitySolid>> solids;
  std::vector<HandCavityReport> cavity_reports;
  HandAnchorBandReport band_report;
};
HandCavitySolid build_hand_cavity_solid(const HandMesh&,double pitch=.001);
HandCavityReport carve_hand_cavity_pocket(HandCavitySolid&,const HandPoints&,
                                        double seed_m=.006,double radius_m=.010);
std::vector<double> hand_plug_signed_distance(const HandCavitySolid&,double depth_m,
                                              const HandPoints&);
void unite_hand_surface_grid(HandSurfaceGrid&,const HandCavitySolid&,double depth_m);
std::pair<HandAnchors,HandAnchorBandReport> clamp_hand_anchor_depth(
    const HandAnchors&,const HandSurfaceScene&,double max_depth_m,
    std::optional<double> min_depth_m={},double pull_m=0,int iterations=4,
    bool articulated=false);
// Call before prepare_hand_clip. Native raw meshes -> cavity/pocket -> SDF union
// -> anchor depth band. The scene is reusable for the final surface solve.
HandSurfacePreparation prepare_hand_surface(const PreparedHumanHand&,
    const HandAnchors&,const std::vector<HandObjectBody>&,
    const HandSurfaceSettings& = {},const HandSurfaceGridOptions& = {});
} // namespace htmr::emr
