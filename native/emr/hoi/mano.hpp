#pragma once
#include "object_stage.hpp"
#include <filesystem>
#include <memory>
namespace at {
class Tensor;
}
namespace htmr::emr::hoi {
using ManoMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
enum class ManoPrecision { Float32, Float64 };
enum class ManoPoseBlendProfile { Ambient, RecordedLocal };
struct ManoOptions {
  // Original ManoAdapter constructs float32; float64 is an explicit
  // injected-model profile.
  ManoPrecision precision = ManoPrecision::Float32;
  bool right = true, flat_hand_mean = false, use_pca = false;
  int num_pca_components = 6, num_betas = 10;
  std::optional<ManoMatrix> template_vertices;
  std::array<int, 5> tip_vertices{744, 320, 443, 554,
                                  671}; // thumb/index/middle/ring/pinky
  ManoPoseBlendProfile pose_blend_profile = ManoPoseBlendProfile::Ambient;
};
struct ManoParameters {
  ManoMatrix global_orient, hand_pose;
  // Empty means original model defaults; one beta row is broadcast over frames.
  ManoMatrix betas, translation;
};
struct NativeManoSequence {
  std::vector<Points> vertices;
  std::vector<std::array<Vec3, 21>> keypoints;
  std::vector<Eigen::Vector3i> faces;
  std::vector<int> skinning_part;
  bool right = true;
};
struct NativeManoRest {
  Points vertices;
  std::array<Vec3, 21> keypoints;
  std::vector<Eigen::Vector3i> faces;
  std::vector<int> skinning_part;
};
class NativeManoModel {
public:
  explicit NativeManoModel(const std::filesystem::path &,
                           const ManoOptions & = {});
  ~NativeManoModel();
  NativeManoModel(NativeManoModel &&) noexcept;
  NativeManoModel &operator=(NativeManoModel &&) noexcept;
  NativeManoModel(const NativeManoModel &) = delete;
  NativeManoSequence forward(const ManoParameters &) const;
  // Differentiable CPU LBS, [T,V,3]. Inputs follow forward's full/PCA pose
  // convention and are cast to the model precision without detaching gradients.
  // Undefined translation/betas use the same zero defaults as forward.
  at::Tensor vertices(const at::Tensor &global_orient,
                      const at::Tensor &hand_pose,
                      const at::Tensor &translation,
                      const at::Tensor &betas) const;
  ManoPrecision precision() const;
  // Zero full pose, exactly ManoAdapter.reference_labels before mesh labeling.
  NativeManoRest flat_rest(const ManoMatrix &betas = {}) const;
  ManoMatrix shaped_template(const ManoMatrix &betas) const;
  int num_betas() const;
  ManoMatrix template_vertices() const;

private:
  friend Vec3 mano_mirror_translation_offset(const std::filesystem::path &,
                                             const std::filesystem::path &,
                                             const std::optional<ManoMatrix> &);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
// Original GRAB float32 zero-pose offset, then float64 mirrored mean.
Vec3 mano_mirror_translation_offset(
    const std::filesystem::path &right_model,
    const std::filesystem::path &left_model,
    const std::optional<ManoMatrix> &subject_template = {});
} // namespace htmr::emr::hoi
