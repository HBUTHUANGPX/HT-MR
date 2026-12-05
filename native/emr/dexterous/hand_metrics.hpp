#pragma once
#include "surface_preparation.hpp"
#include "umr/value.hpp"
namespace htmr::emr {
// Evaluation uses original Torch CPU FK arithmetic, independently of the
// optimization solver's JAX/Frax arithmetic. q = [t(3), axis-angle(3), theta].
enum class HandMetricsPrecision { Float64, CheckerFloat32 };
struct HandMetricsModel {
  HandProductionGeometry geometry;
  RobotKinematics robot;
  std::vector<std::vector<HandMesh>> pad_components;
  std::vector<std::string> pad_finger;
  // check_certified_geometry.py constructs a float32 RobotHand. Other callers
  // retain the established float64 evaluation profile.
  HandMetricsPrecision precision = HandMetricsPrecision::Float64;
};
struct HandMetricsOptions {
  double delta_c=.002, cone_deg=45;
  std::string eq15="grouped";
  std::optional<std::string> name;
  std::optional<uint64_t> ray_retry_seed;
};
struct HandAnchorMetric {
  size_t frame=0,pad=0,nearest_sample=0,nearest_palmar_pad=0;
  std::string pad_link,finger;
  std::vector<std::string> regions;
  double force=0,gap_mm=0,nearest_sample_dist_mm=0,cos_normal=0,
         nearest_palmar_dist_mm=0;
  bool inside=false,within_delta=false,nearest_sample_palmar=false,
       established=false,established_sentence=false,established_grouped=false,
       in_cone=false,correct_region=false,correct_pad=false;
  umr::Value to_value() const;
};
struct HandClipMetrics {
  std::vector<HandAnchorMetric> records;
  size_t num_frames=0;
  std::vector<bool> frame_has_anchor;
  std::optional<std::vector<double>> penetration_mm,penetration_shell_mm,
                                     penetration_cavity_mm;
  HandMetricsOptions options;
  std::optional<std::string> penetration_source;
  umr::Value summary() const;
  umr::Value to_value() const;
  HandClipMetrics with_delta_c(double,const std::vector<std::string>& pad_finger) const;
};
HandMetricsModel prepare_hand_metrics_model(const HandRobotSpec&,
    HandMetricsPrecision = HandMetricsPrecision::Float64);
HandMetricsModel prepare_hand_metrics_model(const HandProductionGeometry&,
    HandMetricsPrecision = HandMetricsPrecision::Float64);
HandClipMetrics evaluate_hand_clip(const HandMetricsModel&,const Eigen::MatrixXd& q,
    const HandAnchors&,const std::vector<HandObjectBody>& bodies={},
    const std::vector<std::optional<HandCavitySolid>>& solids={},
    const HandMetricsOptions& options={});
// Exact raw-triangle Eq.17 and Eq.18 queries; no SDF-grid approximation.
std::vector<double> hand_metrics_mesh_distance(const HandMesh&,const HandPoints&);
std::vector<double> hand_metrics_penetration(const std::vector<HandPoints>&,
    const HandObjectBody&,std::optional<uint64_t> ray_retry_seed={});
std::vector<double> hand_metrics_cavity_penetration(const std::vector<HandPoints>&,
    const HandCavitySolid&,const std::vector<Eigen::Matrix4d>& poses={});
umr::Value aggregate_hand_metrics(const std::vector<HandClipMetrics>&);
umr::Value combine_hand_metric_beds(const std::vector<umr::Value>&);
} // namespace htmr::emr
namespace htmr::emr {
// Raw convex point clouds in field coordinates. One cloud is static; otherwise
// clouds align with poses. Empty/degenerate clouds have zero penetration.
// Original penetration_from_field reuses the last field frame.
struct HandMetricConvexField {
  std::vector<HandPoints> points;
  std::vector<Eigen::Matrix4d> poses;
  std::string kind="pseudo";
};
HandClipMetrics evaluate_hand_field_clip(const HandMetricsModel&,const Eigen::MatrixXd&,
    const HandAnchors&,const HandMetricConvexField&,const HandMetricsOptions& = {});
}
