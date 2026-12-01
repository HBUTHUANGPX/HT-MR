#pragma once
#include "umr/smplx.hpp"
namespace umr {
struct SmplMotion {
  at::Tensor pose, translation, betas;
  std::string gender = "neutral", output_up = "z", scale_mode = "off",
              source_format, source_file;
  double fps = 30., human_scale = 1.;
};
std::pair<std::string, SmplMotion>
select_smpl_motion(const std::filesystem::path &, const std::string &, int64_t);
SmplMotion load_smpl_motion(const std::filesystem::path &);
std::vector<int32_t> slice_frames(int64_t count, int64_t start, int64_t end,
                                  int64_t stride, int64_t maximum);
BodyOutput smpl_motion_batch(const SmplxModel &, const SmplMotion &,
                             const std::vector<int32_t> &frames);
} // namespace umr
