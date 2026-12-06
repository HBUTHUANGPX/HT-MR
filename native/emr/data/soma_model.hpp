#pragma once
#include "umr/array.hpp"
#include <ATen/ATen.h>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
namespace htmr::emr::data {
std::filesystem::path conversion_soma_assets(const std::filesystem::path &explicit_path = {});
struct SomaPoseOutput { at::Tensor joints, vertices; };
// CPU SOMA PCA identity, legacy public rig, no pose correctives.
class ConversionSomaModel {
public:
  explicit ConversionSomaModel(const std::filesystem::path &assets, bool low_lod = true);
  ~ConversionSomaModel();
  const std::vector<std::string> &names() const; // 77, excludes virtual Root
  const std::vector<int64_t> &parents() const; // 77, Hips parent -1
  const std::vector<std::string> &scale_names() const;
  int num_identity_coeffs() const;
  at::Tensor joint_orient() const; // 78 x 3 x 3, includes Root
  void prepare(at::Tensor identity, at::Tensor scales);
  // Input local rotations T x 77 x 3 x 3; float32 output.
  SomaPoseOutput pose(at::Tensor local, at::Tensor translation, bool vertices = true) const;
private:
  struct Impl;
  std::unique_ptr<Impl> p_;
};
} // namespace htmr::emr::data
