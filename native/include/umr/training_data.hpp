#pragma once
#include "umr/legacy_random.hpp"
#include <ATen/ATen.h>
namespace umr {
struct AugmentationOptions {
  double noise = .002, dropout = 0.;
  bool jitter_rotation = true;
};
at::Tensor augment_correspondence(at::Tensor target, LegacyRandom &numpy,
                                  LegacyRandom &python,
                                  const AugmentationOptions &);
} // namespace umr
