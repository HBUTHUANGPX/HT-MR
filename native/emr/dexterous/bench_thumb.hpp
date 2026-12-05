#pragma once
#include "human_preparation.hpp"
#include "production_geometry.hpp"
#include <filesystem>

namespace htmr::emr {
struct ThumbMapFit {
  HandThumbMap map;
  umr::Value meta = umr::Value::object();
};
// Samples are selected before surface preparation; ties use NumPy's even
// rounding.
std::vector<int> thumb_sample_indices(int frames, int count);
ThumbMapFit fit_thumb_map(const HandRobotSpec &,
                          const Eigen::MatrixXd &features,
                          const Eigen::MatrixXd &theta,
                          const Eigen::VectorXd &lower,
                          const Eigen::VectorXd &upper, double ridge = 1e-6,
                          const umr::Value &meta = umr::Value::object(),
                          const Eigen::VectorXd &sample_weight = {});
ThumbMapFit fit_thumb_map_on_hands(
    const HandRobotSpec &, const std::vector<NativeHumanHandInput> &,
    const std::vector<std::string> &clip_ids, int frames_per_clip = 36,
    int heldout = 4, double ridge = 1e-6,
    const umr::Value &meta = umr::Value::object());
Eigen::MatrixXd solve_thumb_targets(const HandRobotSpec &,
                                    const Eigen::MatrixXd &features);
ThumbMapFit fit_default_thumb_map(const HandRobotSpec &, double ridge = 1e-6);
std::filesystem::path save_thumb_map(const ThumbMapFit &,
                                     std::filesystem::path);
// JSON and NumPy NPZ affine maps, or the literal path "synthetic" to fit the
// default procedural training set natively. Caches live in
// cache_root/thumb_maps as thumb_map_<robot>.npz; an empty root disables
// persistent caching.
HandThumbMap load_bench_thumb_map(const HandRobotSpec &,
                                  const std::filesystem::path &path,
                                  const std::filesystem::path &cache_root);
} // namespace htmr::emr
