#pragma once
#include "human_preparation.hpp"
#include "surface_grid.hpp"
namespace htmr::emr {
struct HandSurfaceSettings {
  int surface_iters=0, surface_k=6, surface_passes=2, surface_sg_window=9,
      surface_nonzero_size=0;
  double surface_tol_mm=1, surface_w_pen=300, surface_w_gap=40,
      surface_wt=40, surface_wt_bodies=-1, surface_wr=3000, surface_wj=1000,
      surface_reach_mm=4, surface_w_self=100, surface_skip_far_mm=-1,
      surface_sample_frac=1, surface_info_lambda=1000, anchor_max_depth_mm=-1,
      m_mm=6, anchor_min_depth_mm=-1, anchor_pull_mm=1.5, cavity_plug_mm=-1,
      cavity_pitch=.001, min_cavity_ratio=1.;
  bool anchor_band_bodies=false;
  // Production surface preset follows the original float32 robot-limit boundary.
  bool float32_limits=false;
  bool surface_monotone=false;
  std::string surface_smooth="sg", surface_smooth_bodies;
  // A one-element original body list still activates body-specific settings.
  bool articulated=false;
  bool track_empty=false;
};
struct HandSurfaceStats {
  double depth_mm_max_before=0,depth_mm_max_after=0,
      depth_mm_mean_before=0,depth_mm_mean_after=0,skipped_far_frac=0;
};
struct HandSurfacePass {
  Eigen::MatrixXd q,delta;
  // Accepted step factor: 1, .5, .25, or 0 for rejected/unselected steps.
  Eigen::MatrixXd step_scale;
  std::vector<Eigen::MatrixXd> hessians;
  std::vector<bool> polished;
  Eigen::VectorXd depth_before,depth_after;
  // Original surface indices (after subset), retained for discrete parity.
  std::vector<std::vector<int>> penetration_samples,pad_samples;
  HandSurfaceStats stats;
};
struct HandSurfacePolishResult {
  Eigen::MatrixXd q;
  Eigen::VectorXd far_lower_bound;
  std::vector<int> selected_frames;
  std::vector<HandSurfacePass> passes;
  HandSurfaceStats stats;
  umr::Value timing=umr::Value::object();
};
std::vector<int> hand_surface_subset(const DexterousHandGeometry&,double fraction);
Eigen::VectorXd hand_surface_prior_weights(const HandSurfaceSettings&,int joints);
Eigen::VectorXd hand_surface_far_bound(const DexterousHandModel&,const HandSurfaceScene&,const Eigen::MatrixXd&);
// Lower-level native operations for parent window reuse and independent tests.
// All arrays are computed natively; Hessians/deltas are zero on unselected rows.
HandSurfacePass polish_hand_surface_pass(const DexterousHandModel&,
    const std::vector<DexterousHandFrameInput>&,const HandSurfaceScene&,
    const Eigen::MatrixXd&,const HandSurfaceSettings&,
    const std::optional<std::vector<int>>& selected = {});
Eigen::MatrixXd apply_hand_surface_change(const DexterousHandModel&,
    const Eigen::MatrixXd&,const Eigen::MatrixXd&);
// Reuse native preparation (including cavity union) across pipeline stages.
HandSurfacePolishResult polish_prepared_hand_surface(const DexterousHandModel&,
    const HandPreparedClip&,const HandSurfaceScene&,const Eigen::MatrixXd&,
    const HandSurfaceSettings& = {});
// Production entry: builds its grids from original body meshes + pose tracks.
// Prepared frames contain the robot-pad mapping of anchors (c/alpha/psi/rho).
// The human and raw anchors validate the shared frame order; no precomputed
// distance grid, external surface selection, Jacobian, or Hessian is required.
HandSurfacePolishResult polish_hand_surface(const DexterousHandModel&,
    const PreparedHumanHand&,const HandPreparedClip&,const HandAnchors&,
    const std::vector<HandObjectBody>&,const Eigen::MatrixXd&,
    const HandSurfaceSettings& = {},const HandSurfaceGridOptions& = {});
} // namespace htmr::emr
