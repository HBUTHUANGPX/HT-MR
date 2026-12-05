#pragma once
#include "dataset_inputs_humoto.hpp"
#include <ATen/ATen.h>
namespace htmr::emr::hoi {
struct DatasetHumotoConversion {
  DatasetMixamoClip raw;
  at::Tensor betas, mano_betas, poses, translation;
  std::array<at::Tensor, 2> hand_poses, hand_translation, hand_templates;
  double ground_offset = 0.;
};
DatasetHumotoConversion convert_humoto_raw(const std::filesystem::path &root,
                                           const std::string &sequence,
                                           const HumotoInputOptions &);
} // namespace htmr::emr::hoi
