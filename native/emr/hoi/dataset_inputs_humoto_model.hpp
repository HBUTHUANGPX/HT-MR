#pragma once
#include <ATen/ATen.h>
#include <filesystem>
#include <utility>
#include <vector>
namespace htmr::emr::hoi {
// Dataset-local differentiable original HUMOTO model. Ambient ATen reductions.
class DatasetHumotoModel {
public:
  DatasetHumotoModel(const std::filesystem::path &model, bool smplx);
  std::pair<at::Tensor, at::Tensor>
  forward(const at::Tensor &betas, const at::Tensor &pose,
          const at::Tensor &translation) const;
  at::Tensor shaped_template(const at::Tensor &betas) const;
  at::Tensor rest_lengths(const at::Tensor &betas) const;
  at::Tensor fit(const at::Tensor &target, double regularization = .001) const;
  int beta_count() const { return body_ ? 16 : 10; }
  int joint_count() const { return body_ ? 55 : 16; }
  const std::vector<int> &parents() const { return parent_ids_; }

private:
  bool body_;
  at::Tensor base_, shapes_, posedirs_, regressor_, weights_, parents_;
  std::vector<int> parent_ids_;
};
} // namespace htmr::emr::hoi
