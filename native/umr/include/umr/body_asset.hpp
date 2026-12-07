#pragma once
#include "umr/array.hpp"
#include <optional>
namespace umr {
class SourceAssetObserver {
public:
  virtual ~SourceAssetObserver() = default;
  virtual void file(const std::filesystem::path &, bool regenerated = false) = 0;
  virtual void smplx_model(const std::filesystem::path &, const std::string &gender) = 0;
};
struct BodyAsset {
  std::filesystem::path model;
  std::vector<std::filesystem::path> files;
  std::optional<Array> template_vertices;
  double pose_scale = 1.;
  std::string variant;
};
BodyAsset resolve_body_asset(const std::filesystem::path &, std::string gender,
                             bool load_overlay = true);
} // namespace umr
