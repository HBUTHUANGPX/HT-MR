#pragma once
#include "contact_sources.hpp"
namespace htmr::emr {
struct HandSurfaceGridOptions {
  double spacing=.002, margin=.03;
  int surface_samples=400000;
  std::optional<uint64_t> ray_retry_seed;
};
// ObjectSDFGrid: native build from the original mesh, sampled surface distances,
// original inside semantics, float32 nodes. True (unpadded) x/y/z shape.
struct HandSurfaceGrid {
  Eigen::Vector3d origin;
  double spacing=0;
  Eigen::Vector3i shape;
  std::vector<float> values;
};
struct HandSurfaceSample {
  double distance=0;
  Eigen::Vector3d gradient=Eigen::Vector3d::Zero();
  // Millimetre samplers retain the pre-scale value for the original fused
  // penetration expression fma(-1000, distance_m, -tolerance_mm).
  double distance_m=0;
};
// Direct original inside predicate without sampling or voxelization.
std::vector<bool> hand_surface_mesh_inside(const HandMesh&,const HandPoints&,
    std::optional<uint64_t> retry_seed={});
HandSurfaceGrid build_hand_surface_grid(const HandMesh&,const HandSurfaceGridOptions& = {});
// Reproducible replay of the ORIGINAL random retry inputs (uniform(3)-.5,
// before unitization), in body/chunk call order. No grid values are supplied.
// Every supplied direction must be consumed, and missing inputs are errors.
HandSurfaceGrid build_hand_surface_grid_replay(const HandMesh&,
    const HandSurfaceGridOptions&,const HandPoints& retry_directions);
HandSurfaceSample sample_hand_surface_grid(const HandSurfaceGrid&,const Eigen::Vector3d&);
// Original sd_grad differentiates the millimetre-valued sampler. Scaling the
// already-evaluated metre gradient has a different floating-point order.
HandSurfaceSample sample_hand_surface_grid_mm(const HandSurfaceGrid&,const Eigen::Vector3d&);
double nearest_hand_surface_grid(const HandSurfaceGrid&,const Eigen::Vector3d&);
struct HandSurfaceScene {
  std::vector<HandSurfaceGrid> grids;
  std::vector<std::vector<Eigen::Matrix4d>> poses;
  size_t frames=0;
};
HandSurfaceScene prepare_hand_surface_scene(const std::vector<HandObjectBody>&,size_t frames,
                                            const HandSurfaceGridOptions& = {});
// Union uses sequential minimum, including JAX's equal-value half-gradient
// split (ties on overlapping bodies must not choose an arbitrary body).
HandSurfaceSample sample_hand_surface_scene(const HandSurfaceScene&,size_t frame,const Eigen::Vector3d&);
HandSurfaceSample sample_hand_surface_scene_mm(const HandSurfaceScene&,size_t frame,const Eigen::Vector3d&,bool runtime_spacing=true);
std::vector<HandSurfaceSample> sample_hand_surface_scene_mm(const HandSurfaceScene&,size_t frame,const HandPoints&,bool runtime_spacing=true);
double nearest_hand_surface_scene(const HandSurfaceScene&,size_t frame,const Eigen::Vector3d&);
} // namespace htmr::emr
