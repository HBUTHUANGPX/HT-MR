#pragma once
#include "dataset_inputs.hpp"
#include <memory>
namespace htmr::emr::hoi {
// Raw GLB data stays native. No converted NPZ or Python dependency.
struct DatasetGlbMesh {
  RawMesh mesh;
  Eigen::Matrix<int64_t, Eigen::Dynamic, 4, Eigen::RowMajor> joints;
  ManoMatrix weights;
};
struct DatasetGlbSkin {
  std::vector<int> joints;
  std::vector<Pose> inverse_bind;
};
struct DatasetGlbNode {
  std::string name;
  int parent = -1, mesh = -1, skin = -1;
};
struct DatasetGlbTrs {
  Vec3 translation, scale;
  Eigen::Vector4d quaternion_xyzw;
};
using DatasetGlbTransforms = std::vector<std::vector<Pose>>;
class DatasetGlbScene {
public:
  explicit DatasetGlbScene(const std::filesystem::path &);
  const std::vector<DatasetGlbNode> &nodes() const;
  std::vector<double> key_times(std::optional<int> node = {}) const;
  ManoMatrix accessor(size_t) const;
  DatasetGlbMesh mesh(size_t) const;
  DatasetGlbSkin skin(size_t = 0) const;
  std::vector<std::vector<DatasetGlbTrs>>
      local_trs(std::span<const double>) const;
  DatasetGlbTransforms global_transforms(std::span<const double>) const;

private:
  struct Impl;
  std::shared_ptr<const Impl> impl_;
};
std::vector<Points>
dataset_skin_vertices(const DatasetGlbMesh &, const DatasetGlbSkin &,
                      const DatasetGlbTransforms &,
                      std::optional<std::vector<size_t>> select = {});
} // namespace htmr::emr::hoi
