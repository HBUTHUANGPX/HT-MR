#pragma once
#include "hoi_metrics.hpp"

namespace htmr::emr::eval::hoi_eval {
struct HumotoMetricInputOptions {
  // Original load_humoto_hoi root: converted NPZ directory, not raw GLB root.
  std::filesystem::path converted_root, body_models, mano_models, cache_root;
  std::optional<std::pair<int64_t, int64_t>> window;
  std::optional<size_t> max_frames;
  double contact_pad_s = .5;
};
// sequence is name or name/object; ClipEntry supplies any @start-stop
// separately. Uses converted fps, object-local meshes and Z-up poses without
// reconversion. Anchors are extracted uncached on the complete contact/window
// crop BEFORE max_frames is applied. cache_root is retained for downstream
// evaluation SDFs.
HoiMetricInput load_humoto_metric_input(const std::string &sequence,
                                        const HumotoMetricInputOptions &);
} // namespace htmr::emr::eval::hoi_eval
