#pragma once
#include <filesystem>
#include <limits>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
namespace htmr::emr::data {
// CLI resolves split names and appends their clips to moves. Conversion sorts,
// deduplicates, and applies the shard before choosing the shared skeleton.
struct BonesOptions {
  std::filesystem::path soma_dir, out_dir, body_models;
  std::vector<std::string> moves;
  double ground_offset = std::numeric_limits<double>::quiet_NaN();
  int shard_index = 0, shard_count = 1;
  int batch = 512, fit_iters = 200;
  double prior = 1e-4, smooth = 1.;
  std::string device; // empty: CUDA if available, otherwise CPU
};
// Writes complete AMASS NPZ files and conversion_summary[_i].json; returns
// that summary. Throws on invalid options, malformed SOMA input or I/O errors.
nlohmann::json convert_bones_seed_to_smplx(const BonesOptions &);
int bones_main(int argc, char **argv);
} // namespace htmr::emr::data
