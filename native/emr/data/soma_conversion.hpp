#pragma once
#include "soma_model.hpp"
#include "bvh_io.hpp"
#include <nlohmann/json.hpp>
#include <map>
#include <tuple>
namespace htmr::emr::data {
using SomaRest = std::map<std::string, Eigen::Vector3d>;
using SomaPairs = std::vector<std::tuple<std::string,std::string,double>>;
struct SomaConversionRig {
  std::map<std::string,std::string> rot_source;
  std::map<std::string,std::pair<std::string,std::string>> bone_child;
  std::map<std::string,std::tuple<std::string,std::string,std::string>> scaled;
  std::map<std::string,Eigen::Matrix3d> pre;
};
SomaConversionRig style_soma_rig();
struct SomaFitSample { const BvhMotion *motion; std::vector<int64_t> keep; };
class SomaConversionBody {
public:
  explicit SomaConversionBody(const SomaRest &rest_bvh, const std::string &foot_offset = "flat",
      const SomaConversionRig &rig = style_soma_rig(), const std::filesystem::path &assets = {});
  int64_t idx(const std::string &name) const;
  void prepare();
  at::Tensor rest() const;
  // Double precision inputs and outputs; model evaluation is float32.
  SomaPoseOutput pose(at::Tensor local, at::Tensor translation, bool vertices = true) const;
  nlohmann::ordered_json fit_to_motion(const std::vector<SomaFitSample> &samples, const SomaPairs &pairs,
      int n_coeffs = 32, double reg = 1e-5, int rounds = 2,
      std::pair<double,double> shoulder_range = {.85,1.25});
  std::vector<std::string> names;
  std::vector<int64_t> parents;
  int n_id;
  at::Tensor identity, scale, rest_joints, offsets, orient;
  double rest_ground_y = 0;
  SomaConversionRig rig;
  nlohmann::ordered_json scale_report, fit_report;
private:
  std::filesystem::path assets_;
  ConversionSomaModel model_;
  SomaRest rest_bvh_;
  std::string foot_offset_;
  std::vector<std::string> scale_names_;
  void set_offsets();
  void set_rest_ground();
};
at::Tensor transfer(const BvhMotion &motion, const std::vector<int64_t> &keep, const SomaConversionBody &body);
at::Tensor soma_rotvec(at::Tensor local);
// Poses are T x 77 x 3 axis-angle; writes the SOMA-X keep_root=false NPZ schema.
void save_soma_npz(const std::filesystem::path &path, const SomaConversionBody &body,
                   at::Tensor poses, at::Tensor transl, const umr::Cache &extra_arrays = {});
} // namespace htmr::emr::data
