#pragma once
#include "contact_sources.hpp"
#include <array>
#include <cstdint>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>
namespace htmr::emr {
struct HandObjectPartsTrace;
struct InteractionMeshSettings {
  double laplacian_weight = 500, exp_decay_k = 30;
  int object_samples = 50;
  std::uint64_t sampler_seed = 0;
  double sampler_sigma = .010, sampler_alpha = 30, smooth_weight = 2.5,
         reference_fps = 50;
  double warmup_weight = 1, pose_prior_weight = .1, wrist_t_weight = 100,
         wrist_r_weight = 1;
  double wrist_t_limit = .05, wrist_r_limit = .78539816339744830962,
         step_size = .1;
  int iters_first = 20, iters = 10, warmup_iters_first = 20, warmup_iters = 0;
  double convergence = .002, qp_tol = 1e-7, row_penalty = 1e4,
         pen_tolerance = .001, pen_query = .05;
  int parts_per_link = 4, samples_per_link = 256, cluster_size = 16,
      clusters_checked = 3;
  int rows_per_part = 4, max_pen_rows = 96, max_self_rows = 24;
  double exit_plane_depth = .25;
  int output_sg_window = 7, output_sg_order = 3;
  double self_margin = .001, self_tolerance = .0005, self_band = .015,
         cavity_plug_mm = 0;
};
struct InteractionKeypointMap {
  std::array<std::string, 21> links;
  std::array<std::string, 2> palm_links;
  std::vector<std::string> collision_excluded;
  static InteractionKeypointMap for_robot(const std::string &);
};
using InteractionKeypoints = Eigen::Matrix<double, 21, 3>;
struct InteractionMeshFrame {
  Eigen::MatrixXd A, C, AtA, AtC;
  Eigen::Matrix<double, 20, 3> directions;
  Eigen::Matrix3d palm_rotation;
  Eigen::Vector3d palm_origin;
  std::vector<std::vector<DexterousHandPlane>> planes;
  std::vector<std::vector<double>> widths;
  std::vector<bool> part_valid;
  double smooth_weight = 0;
};
// Only aggregate flags from the original final solver cost_log. An absent
// log (interaction-mesh/keypoints) is distinct from a present empty log.
struct HandFeasibilitySummary {
  std::size_t feasible_count = 0, frame_count = 0;
  double fraction() const;
};
HandFeasibilitySummary summarize_hand_feasibility(const std::vector<bool> &);
struct InteractionMeshResult {
  Eigen::MatrixXd q, q_raw, q_solver;
  std::vector<Eigen::Matrix3d> palm_rotation;
  HandPoints palm_origin, object_points_local;
  std::vector<int> stage1_iterations, stage2_iterations;
  std::vector<double> penetration_mm;
  double topology_seconds=0,scan_seconds=0,filter_seconds=0;
  // Original keypoints has no cost_log: retarget leaves this disengaged.
  std::optional<HandFeasibilitySummary> feasibility;
  std::optional<double> feasible_frames() const;
};
Eigen::Matrix3d interaction_palm_frame(const InteractionKeypoints &);
Eigen::MatrixXd interaction_laplacian(const HandPoints &, double decay_k);
HandPoints interaction_sample_object(const HandMesh &, const HandPoints &tips,
                                     int count, std::uint64_t seed,
                                     double sigma, double alpha);
// Non-owning model: caller keeps it alive. World planes and widths are produced
// by object_parts; cavity plugs must already be included by the caller.
// Pass part_trace to preserve the original local-plane offset arithmetic;
// world planes alone cannot recover that floating-point evaluation order.
class InteractionMeshRetargeter {
public:
  InteractionMeshRetargeter(
      const DexterousHandModel &, InteractionMeshSettings = {},
      InteractionKeypointMap =
          InteractionKeypointMap::for_robot("sharpa_wave"));
  std::vector<InteractionMeshFrame>
  frame_data(const std::vector<InteractionKeypoints> &,
             const std::vector<HandObjectBody> &,
             const std::vector<DexterousHandFrame> &,
             const std::vector<std::vector<double>> &plane_widths, double fps,
             HandPoints *sampled_local = nullptr,
             const HandObjectPartsTrace *part_trace = nullptr) const;
  InteractionMeshResult
  retarget(const std::vector<InteractionKeypoints> &,
           const std::vector<HandObjectBody> &,
           const std::vector<DexterousHandFrame> &,
           const std::vector<std::vector<double>> &plane_widths,
           double fps = 30,
           const HandObjectPartsTrace *part_trace = nullptr) const;

private:
  struct Cluster {
    std::vector<int> members;
    Eigen::Vector3d center;
    double radius;
  };
  struct LinkSamples {
    int link;
    HandPoints points;
    Eigen::Vector3d center;
    double radius;
    std::vector<Cluster> clusters;
  };
  const DexterousHandModel &model_;
  InteractionMeshSettings settings_;
  InteractionKeypointMap map_;
  Eigen::Matrix3d align_;
  std::vector<LinkSamples> collision_;
  int max_clusters_ = 0;
};
} // namespace htmr::emr
