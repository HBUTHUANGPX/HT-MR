#pragma once
#include "head_fit.hpp"
#include <filesystem>
namespace htmr::emr::hoi {
struct NeutralHeadAsset {
  StandardHead head;
  Matrix joints;
  std::size_t vertex_count = 0;
};
// Loads v_template/J_regressor/weights directly through native umr-storage.
// Matches create_body_model(dtype=float64) followed by head_fit.smplx_head().
NeutralHeadAsset load_neutral_head(const std::filesystem::path& npz);
}
