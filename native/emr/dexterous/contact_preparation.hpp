#pragma once
#include "human_preparation.hpp"
namespace htmr::emr {
using HandActivity = Eigen::ArrayXX<bool>;
struct HandContactCleanup {
  double min_on = .1, min_off = .1, onset_sync = .2, pre_roll = 0.;
  bool sync_last = true;
};
struct HandForceBalance {
  double nominal_force = 3.;
  std::optional<double> force_unit;
  int prior_window = 11;
  double deviation_weight = 1., smooth_weight = 2., total_weight = 100.,
         force_weight = 3., torque_weight = 3., torque_length = .02;
  int min_contacts = 2, center_iterations = 2;
};
struct HandBalancedForces {
  HandAnchors anchors;
  bool converged = false;
};
HandActivity postprocess_hand_activity(const HandActivity &, double fps,
                                       const HandContactCleanup & = {});
Eigen::MatrixXd nominal_hand_forces(const Eigen::MatrixXd &,
                                    const HandActivity &,
                                    const HandForceBalance & = {});
HandBalancedForces balance_hand_forces(const HandAnchors &,
                                       const HandForceBalance & = {});
HandAnchors pressure_hand_forces(const HandAnchors &, double scale = 1.);
enum class HandContactKind { Video, Pressure, Proximity };
struct HandContactPipeline {
  int smooth_window = 11;
  double min_weight = 0.;
  std::optional<HandContactCleanup> cleanup;
  HandForceBalance balance;
  double pressure_scale = 1.;
  // eval.grab_bench.clip_from_episode constructs ContactAnchors once more
  // when attaching episode metadata. Its direction normalization is numeric
  // behavior; plain contact.pipeline.anchors_from_source does not do this.
  bool episode_metadata = false;
};
// Raw non-negative per-vertex source weights -> physical regional force
// targets.
HandAnchors hand_anchors_from_weights(const PreparedHumanHand &,
                                      const Eigen::MatrixXd &, HandContactKind,
                                      const HandContactPipeline & = {});
} // namespace htmr::emr
