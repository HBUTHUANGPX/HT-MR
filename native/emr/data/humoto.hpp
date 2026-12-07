#pragma once
#include "emr/hoi/dataset_inputs_humoto_convert.hpp"
#include <nlohmann/json.hpp>
namespace htmr::emr::data {
int humoto_to_smplx_main(int, char **);
int humoto_object_parts_main(int, char **);
namespace humoto_detail {
using Json = nlohmann::ordered_json;
struct Conversion {
  hoi::DatasetHumotoConversion value;
  Json limb_fit, mano_fit, report;
  std::vector<Eigen::Matrix3d> offsets;
};
Conversion convert(const std::filesystem::path &, const std::string &,
                   const hoi::HumotoInputOptions &,
                   const Conversion * = nullptr);
} // namespace humoto_detail
} // namespace htmr::emr::data
