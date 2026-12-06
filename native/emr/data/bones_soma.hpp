#pragma once
#include <filesystem>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
namespace htmr::emr::data {
struct BonesSomaOptions {
  std::filesystem::path raw_dir, metadata, out_dir, moves_file;
  std::vector<std::string> moves;
  int step = 4, shard_index = 0, shard_count = 1;
  bool overwrite = false;
};
// Conversion failures are recorded per move and processing continues. Invalid
// configuration, metadata, identity archives, or output I/O errors throw.
nlohmann::json convert_bones_seed_to_soma(const BonesSomaOptions &);
int bones_soma_main(int argc, char **argv);
} // namespace htmr::emr::data
