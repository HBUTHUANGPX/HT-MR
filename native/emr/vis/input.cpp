#include "input.hpp"
#include "emr/eval/hoi_humoto_input.hpp"
#include "emr/eval/hoi_reports.hpp"
#include "emr/hoi/dataset_inputs.hpp"
#include "emr/hoi/hoi_clips.hpp"
#include "emr/human/motion.hpp"
#include "emr/locomotion/cli_options.hpp"
namespace htmr::emr::vis {
namespace fs = std::filesystem;
using eval::hoi_eval::from_value;
HumanMotion load_human_source(const LocomotionResult &result,
                              const EmrRoots &roots, const fs::path &repo,
                              const fs::path &models) {
  const auto meta = from_value(result.meta), hm = meta.at("human_meta");
  auto format = hm.value("format", "");
  if (format != "auto" && format != "amass_npz" && format != "soma_npz")
    throw std::invalid_argument("unsupported human source format: " + format);
  const auto root = hm.value("source_root", "data");
  if (root != "data" && root != "repo")
    throw std::invalid_argument("unknown human source root: " + root);
  auto source = hm.at("source").get<std::string>();
  auto motion = load_motion_npz(root == "data" ? resolve_emr_data(roots, source)
                                               : repo / source,
                                models, roots.data, repo);
  if (hm.contains("frames")) {
    const auto &a = hm.at("frames");
    motion = motion.slice(a[0].is_null() ? 0 : a[0].get<int>(),
                          a[1].is_null() ? std::optional<int>{}
                                         : std::optional<int>{a[1].get<int>()},
                          a[2].is_null() ? 1 : a[2].get<int>());
  }
  return motion;
}
HoiDisplayInput load_hoi_display(const hoi::HoiResult &result,
                                 const EmrRoots &roots, const fs::path &repo) {
  auto meta = from_value(result.meta);
  std::string id = result.clip;
  if (meta.contains("input") && meta["input"].contains("clip_id") &&
      !meta["input"]["clip_id"].is_null() &&
      !meta["input"]["clip_id"].get<std::string>().empty())
    id = meta["input"]["clip_id"].get<std::string>();
  auto entry = hoi::parse_clip_id(id);
  auto models =
      environment_root("EMR_BODY_MODELS_DIR", roots.data / "body_models", repo);
  auto mano =
      environment_root("EMR_MANO_DIR", roots.data / "body_models", repo);
  std::optional<size_t> max;
  if (meta.contains("max_frames") && !meta["max_frames"].is_null())
    max = meta["max_frames"].get<size_t>();
  HoiDisplayInput out;
  out.dataset = entry.dataset;
  if (entry.dataset == "grab" || entry.dataset == "humoto") {
    hoi::GrabHoiInput input;
    if (entry.dataset == "grab") {
      hoi::GrabInputOptions options;
      options.window = entry.window;
      options.max_frames = max;
      input = hoi::load_grab_hoi_input(
          entry.sequence,
          environment_root("EMR_GRAB_DIR",
                           roots.data / "raw_datasets/dexterous/grab", repo),
          models, mano, options);
    } else {
      eval::hoi_eval::HumotoMetricInputOptions options;
      options.converted_root = roots.data / "datasets/hoi/humoto_smplx";
      options.body_models = models;
      options.mano_models = mano;
      options.cache_root = roots.cache;
      options.window = entry.window;
      options.max_frames = max;
      auto loaded =
          eval::hoi_eval::load_humoto_metric_input(entry.sequence, options);
      for (auto &p : loaded.parts)
        out.parts.push_back({{p.mesh.vertices, p.mesh.faces}, p.poses});
      input = std::move(loaded.input);
    }
    if (out.parts.empty())
      out.parts.push_back({input.object_mesh, input.object.object_poses});
    out.body = std::move(input.body);
    out.hands = std::move(input.hands);
    out.object_poses = std::move(input.object.object_poses);
    out.table_mesh = std::move(input.table_mesh);
    if (input.object.table)
      out.table_poses = std::move(input.object.table->poses);
  } else if (entry.dataset == "arctic") {
    hoi::NativeHoiInputOptions options;
    options.body_models = models;
    options.mano_models = mano;
    options.window = entry.window;
    options.max_frames = max;
    auto input = hoi::load_arctic_hoi_input(
        environment_root("EMR_ARCTIC_DIR",
                         roots.data / "raw_datasets/dexterous/arctic", repo),
        entry.sequence, options);
    if (!input.body)
      throw std::invalid_argument("HOI visualization requires source body");
    out.body = std::move(input.body->motion);
    out.object_poses = std::move(input.object.object_poses);
    for (int s = 0; s < 2; ++s)
      out.hands[s] = std::move(input.hands[s].world);
    for (auto i : input.selected_bodies)
      out.parts.push_back({std::move(input.raw_bodies.at(i).mesh),
                           std::move(input.raw_bodies.at(i).poses)});
  } else
    throw std::invalid_argument("unsupported HOI dataset: " + entry.dataset);
  return out;
}
} // namespace htmr::emr::vis
