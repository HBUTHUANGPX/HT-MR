#include "umr/training_data.hpp"
#include "umr/value.hpp"
#include <cmath>
extern "C" {
void cblas_sgemm64_(int, int, int, int64_t, int64_t, int64_t, float,
                    const float *, int64_t, const float *, int64_t, float,
                    float *, int64_t);
void cblas_sgemv64_(int, int, int64_t, int64_t, float, const float *, int64_t,
                    const float *, int64_t, float, float *, int64_t);
}
namespace umr {
at::Tensor augment_correspondence(at::Tensor target, LegacyRandom &numpy,
                                  LegacyRandom &python,
                                  const AugmentationOptions &options) {
  if (target.device() != at::Device(at::kCPU) ||
      target.scalar_type() != at::kFloat || target.dim() != 2 ||
      target.size(1) != 3)
    throw Error("ValueError", "Training source requires CPU float32 Nx3");
  auto source = target.contiguous().clone();
  int64_t n = source.size(0);
  if (options.jitter_rotation) {
    double angle = -.05 + (.05 - (-.05)) * python.uniform();
    float c = std::cos(angle), s = std::sin(angle);
    float rotation[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
    auto rotated = at::empty_like(source);
    if (n == 1)
      cblas_sgemv64_(101, 111, 3, 3, 1.f, rotation, 3, source.data_ptr<float>(),
                     1, 0.f, rotated.data_ptr<float>(), 1);
    else if (n)
      cblas_sgemm64_(101, 111, 112, n, 3, 3, 1.f, source.data_ptr<float>(), 3,
                     rotation, 3, 0.f, rotated.data_ptr<float>(), 3);
    source = rotated;
  }
  auto *data = source.data_ptr<float>();
  if (options.dropout > 0.) {
    std::vector<int64_t> kept, dropped;
    for (int64_t i = 0; i < n; ++i)
      (numpy.uniform() > options.dropout ? kept : dropped).push_back(i);
    if (!dropped.empty()) {
      if (kept.empty())
        throw Error("ValueError",
                    "'a' cannot be empty unless no samples are taken");
      for (auto i : dropped) {
        auto from = kept[numpy.interval(kept.size() - 1)];
        for (int k = 0; k < 3; ++k)
          data[i * 3 + k] = data[from * 3 + k];
      }
    }
  }
  if (options.noise > 0.)
    for (int64_t i = 0; i < n * 3; ++i) {
      float value = numpy.normal();
      data[i] = data[i] + value * float(options.noise);
    }
  auto order = numpy.permutation(n);
  auto result = at::empty_like(source);
  auto *out = result.data_ptr<float>();
  for (int64_t i = 0; i < n; ++i)
    for (int k = 0; k < 3; ++k)
      out[i * 3 + k] = data[order[i] * 3 + k];
  return result;
}
} // namespace umr
