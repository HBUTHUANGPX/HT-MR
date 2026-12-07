#pragma once
#include "emr/hoi/mano.hpp"
#include "umr/value.hpp"

namespace htmr::emr {
struct HandObjectBody;
struct HandSurfaceGrid;
// human.penetration_fix.PenetrationFixSettings: lengths are in metres;
// optimization translation offsets and sampled distances are in millimetres.
struct DexterousPenetrationFixSettings {
  double tolerance_m = .001, keep_m = .002;
  double w_pen = 10., w_keep = .3, w_rot = 100., w_transl = .01;
  double w_smooth = 10.;
  int iters = 300;
  double lr = .01, grid_m = .002, grid_margin_m = .03;
  int surface_samples = 400000;
  umr::Value to_value() const;
};

struct DexterousPenetrationFixResult {
  hoi::ManoParameters parameters;
  hoi::NativeManoSequence sequence;
  hoi::NativeManoRest rest;
  // Python fixed_episode metadata: settings followed by fix_penetration report.
  umr::Value report = umr::Value::object();
};

// Inputs are borrowed and never modified. Supply the canonical right-hand
// subject template with flat_hand_mean=true and a full 45-value hand pose.
// Empty cache_dir disables disk caching; fast_prep enables a bounded grid memo.
DexterousPenetrationFixResult apply_dexterous_penetration_fix(
    const std::filesystem::path &model_path,
    const hoi::ManoOptions &model_options,
    const hoi::ManoParameters &parameters, const HandObjectBody &object,
    const DexterousPenetrationFixSettings &settings = {},
    const std::filesystem::path &cache_dir = {}, bool fast_prep = false);

// Reuse an already constructed model and raw-mesh SDF. Object poses are
// body-to-world; empty/one pose means a fixed body. Frame order is preserved.
DexterousPenetrationFixResult apply_dexterous_penetration_fix(
    const hoi::NativeManoModel &model, const hoi::ManoParameters &parameters,
    const std::vector<Eigen::Matrix4d> &object_poses,
    const HandSurfaceGrid &grid,
    const DexterousPenetrationFixSettings &settings = {});
} // namespace htmr::emr
