#pragma once
#include "hand_pair.hpp"
#include "hand_labels.hpp"
#include "emr/hoi/dataset_inputs.hpp"

namespace htmr::emr {
// Raw dataset preparation only. CLI policy, robot settings and solving belong
// to the caller. Left hands are returned in the mirrored right-hand scene.
struct DexterousBenchInputOptions {
  std::string dataset = "grab";
  std::filesystem::path root, mano_models;
  std::filesystem::path repository_root;
  double fps = 30., contact_pad_s = .5, crop_threshold = .010;
  std::string crop = "contact", hand_template = "auto", side = "right";
  // Empty means side; use "both" for a shared bimanual crop.
  std::string contact_hands;
  std::optional<std::pair<int64_t, int64_t>> window;
  std::optional<std::size_t> max_frames;
  std::optional<hoi::OakInk2Primitive> oakink2_clip;
  double proximity_threshold = .0045;
  std::string onset_sync = "last", pen_fill = "cavity";
  HandContactPipeline pipeline;
  double min_cavity_ratio = 1.;
  bool anchor_cache = true, fast_prep = false;
  // Empty: $EMR_CACHE_DIR/grab_anchors or <repo>/cache/grab_anchors.
  std::filesystem::path cache_dir, object_parts;
  int object_max_planes = 32;
  std::string anchor_source = "mesh";
  bool fix_penetration = false;
};
struct DexterousBenchManoInput {
  // Model/template/parameters already use the canonical right-hand convention.
  std::filesystem::path model;
  hoi::ManoMatrix template_vertices;
  hoi::ManoParameters parameters;
  hoi::NativeManoRest rest;
};
struct DexterousBenchInput {
  HandPairInput scene;
  HandAnchors grading_anchors;
  // Original hand remains available for human penetration diagnostics even
  // when scene.human is replaced with the corrected solver demonstration.
  NativeHumanHandInput grading_human;
  umr::Value metadata = umr::Value::object();
  umr::Value grading_anchor_metadata = umr::Value::object();
  umr::Value solver_anchor_metadata = umr::Value::object();
  umr::Value penetration_fix_report = umr::Value::object();
  std::vector<std::optional<HandCavitySolid>> metric_solids;
  std::vector<std::string> body_names;
  std::string name, label;
  double load_seconds = 0., anchor_seconds = 0., preparation_seconds = 0.;
  std::optional<DexterousBenchManoInput> mano_input;
};
DexterousBenchInput prepare_dexterous_bench_input(
    const std::string &sequence, const DexterousBenchInputOptions & = {});
// Python contact/keypoint_anchors.py: seed-0 area-uniform object samples,
// five samples per bone, palm centre, nearest-mode temporal median activity.
HandAnchors hand_anchors_from_keypoints(
    const std::vector<HandKeypoints> &, const HandObjectBody &,
    double reach = .012, double palm_reach = .020, int samples = 5,
    int surface_samples = 60000);
umr::Value dexterous_penetration_fix_settings();
// Recompute solver-only proximity targets from scene.human after a MANO fix.
// Grading anchors and their metadata are retained. Uses the same cache policy.
void rebuild_dexterous_bench_anchors(DexterousBenchInput &,
                                    const DexterousBenchInputOptions &);
} // namespace htmr::emr
