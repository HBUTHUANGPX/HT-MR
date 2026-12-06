#pragma once
#include "umr/smplx.hpp"
#include <Eigen/Core>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <utility>
#include <vector>
namespace htmr::emr::data {
// Float32 conversion adapter over umr::SmplxModel, CPU by default.
// Matches smplx.create(use_pca=false) conversion defaults.
// Input hand rotations are offsets from the learned hand means unless flat=true.
class ConversionSmplxModel {
public:
  explicit ConversionSmplxModel(const std::filesystem::path &root,
                                 int num_betas = 16, bool flat = false,
                                 at::Device device = at::kCPU);
  umr::BodyOutput forward(at::Tensor betas, at::Tensor pose,
                          at::Tensor translation = {}) const;
  at::Tensor limb_lengths(const at::Tensor &betas,
      const std::vector<std::pair<int,int>> &pairs) const;
  at::Tensor fit_betas(const at::Tensor &target,
      const std::vector<std::pair<int,int>> &pairs, double reg = .001) const;
  int num_betas() const { return count_; }
private:
  umr::SmplxModel model_;
  int count_;
  at::Device device_;
  at::Tensor mean_;
};
using RestPositions = std::map<std::string, Eigen::Vector3d>;
RestPositions rest_positions(const std::filesystem::path &);
Eigen::Matrix3d min_rotation(const Eigen::Vector3d &, const Eigen::Vector3d &);
Eigen::Matrix3d min_rotation_float32(const Eigen::Vector3f &, const Eigen::Vector3d &);
Eigen::Vector3d matrix_rotvec(const Eigen::Matrix3d &);
double percentile(std::vector<double>, double);
double decimal_round(double, int);
std::string python_json(const nlohmann::json &);
} // namespace htmr::emr::data
