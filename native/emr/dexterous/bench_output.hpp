#pragma once

#include "hand_metrics.hpp"
#include "hand_pipeline.hpp"
#include "umr/array.hpp"
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace htmr::emr {

struct HandBenchMethod {
  std::string name;
  HandPipelineResult result;
  std::optional<HandClipMetrics> metrics;
  // Original pipeline info (timing, object_info, diagnostics, pair_solve, etc.).
  // Supplied members override derived defaults, including nested members.
  // q_raw/q_init and the transient _state are never copied into row JSON.
  umr::Value info = umr::Value::object();
  double seconds = 0;
  // Already transformed by hand_left_from_mirrored, supplied by the caller.
  std::optional<Eigen::MatrixXd> left_robot;
  // Extra original ClipMetrics.meta fields; eq15/penetration_source default
  // from metrics. Retained separately because HandClipMetrics has no meta map.
  umr::Value metrics_meta = umr::Value::object();
};

umr::Cache hand_metrics_npz(const HandClipMetrics&, const std::string& prefix = "",
                          const umr::Value& meta = umr::Value::object());
HandClipMetrics hand_metrics_from_npz(const umr::Cache&, const std::string& prefix = "",
                                     umr::Value* meta = nullptr);
// Populates the row's method record, including summary, fps, seconds,
// solve_seconds, timing and diagnostics. Unavailable diagnostics stay null;
// callers can supply the original measurements in info rather than invent them.
umr::Value hand_bench_method_info(const HandBenchMethod&);
// Original eval.bench.human_eq18. A disengaged mask defaults to frames
// carrying anchors; provide that mask when the raw surface overload is used.
// All distances are evaluated on the true body meshes / filled solids.
umr::Value hand_bench_human_eq18(
    const std::vector<HandPoints>& surface,
    const std::vector<HandObjectBody>& bodies,
    const std::vector<std::optional<HandCavitySolid>>& solids = {},
    const std::optional<std::vector<bool>>& frame_mask = {},
    std::optional<std::uint64_t> ray_retry_seed = {});
umr::Value hand_bench_human_eq18(
    const PreparedHumanHand&, const HandAnchors&,
    const std::vector<HandObjectBody>& bodies,
    const std::vector<std::optional<HandCavitySolid>>& solids = {},
    const std::optional<std::vector<bool>>& frame_mask = {},
    std::optional<std::uint64_t> ray_retry_seed = {});
umr::Cache make_hand_bench_clip_arrays(
    const std::vector<HandBenchMethod>&, const HandAnchors&, double fps,
    const umr::Value& metadata,
    const umr::Value& anchor_metadata = umr::Value::object());
umr::Value make_hand_bench_clip_row(const umr::Value& row_metadata,
                                  const std::vector<HandBenchMethod>&);
// row_metadata supplies clip/sequence/side, source frame bounds, template,
// settings/key, human_eq18, preparation/clip/score seconds and run flags.
umr::Value save_hand_bench_clip(
    const std::filesystem::path& npz_path, const std::filesystem::path& row_path,
    const std::vector<HandBenchMethod>&, const HandAnchors&, double fps,
    const umr::Value& metadata, const umr::Value& anchor_metadata,
    const umr::Value& row_metadata);

struct HandBenchResume {
  umr::Value row;
  std::map<std::string, HandClipMetrics> metrics;
  std::map<std::string, umr::Value> metrics_meta;
};
// Same subset/key/optional-template eligibility as eval.grab_bench.load_clip.
// Missing, unreadable, malformed or incompatible results are cache misses.
std::optional<HandBenchResume> load_hand_bench_clip(
    const std::filesystem::path& npz_path, const std::filesystem::path& row_path,
    const std::string& settings_key, const std::vector<std::string>& methods,
    const std::optional<std::string>& expected_template = {},
    std::string* miss_reason = nullptr);

using HandBenchMetrics = std::map<std::string, std::vector<HandClipMetrics>>;
// One vector per paired sequence, in mm; negatives indicate capsule overlap.
using HandBenchGaps = std::map<std::string, std::vector<Eigen::VectorXd>>;
HandBenchGaps load_hand_bench_gaps(
    const DexterousHandModel&, const std::filesystem::path& run_dir,
    const std::vector<umr::Value>& rows, const std::vector<std::string>& methods);

struct HandBenchSummaryOptions {
  std::string dataset = "grab", robot = "sharpa_wave";
  // Empty title/label overrides use the original script's names.
  std::string dataset_title, robot_title;
  std::vector<std::string> methods;
  std::map<std::string, std::string> labels;
  umr::Value settings = umr::Value::object();
  std::optional<std::string> manifest;
  std::vector<std::string> sides = {"right"};
  int pair_rounds = 0;
  std::optional<std::vector<std::string>> paired_methods;
};
struct HandBenchSummary {
  umr::Value payload;
  std::string markdown;
};
std::size_t hand_bench_trajectory_frames(const std::vector<umr::Value>& rows);
// Each metrics[method] vector aligns with rows, including resumed rows.
// The original JSON has settings/fps/results/clips; per-hand and hand-gap
// reporting are Markdown only. This preserves that schema.
HandBenchSummary make_hand_bench_summary(
    const std::vector<umr::Value>& rows, const HandBenchMetrics&,
    const HandBenchSummaryOptions&, const HandBenchGaps& = {});
void save_hand_bench_summary(const std::filesystem::path& json_path,
                             const std::filesystem::path& markdown_path,
                             const HandBenchSummary&);

} // namespace htmr::emr
