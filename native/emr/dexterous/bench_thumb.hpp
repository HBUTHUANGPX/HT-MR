#pragma once
#include "human_preparation.hpp"
#include "production_geometry.hpp"
#include <filesystem>

namespace htmr::emr {
// JSON and NumPy NPZ affine maps, or the literal path "synthetic" to fit the
// default procedural training set natively. Caches live in cache_root/thumb_maps
// as thumb_map_<robot>.npz; an empty root disables persistent caching.
HandThumbMap load_bench_thumb_map(const HandRobotSpec &,
                                 const std::filesystem::path &path,
                                 const std::filesystem::path &cache_root);
} // namespace htmr::emr
