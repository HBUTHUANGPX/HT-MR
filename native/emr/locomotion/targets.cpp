#include "targets.hpp"
#include <cmath>
#include <stdexcept>

namespace htmr::emr {
std::vector<HumanPose> targets(const std::vector<HumanPose>& poses,
                              const std::vector<TargetSpec>& spec,
                              const std::vector<int>& hips,
                              const Eigen::Vector3d& root_offset,
                              const ScaleParams& s, TargetContext context,
                              int frame, int frames) {
  if (poses.size() < spec.size() || hips.empty())
    throw std::invalid_argument("target pose/hip dimensions");
  if (frames <= 0 || frame < 0 || frame >= frames)
    throw std::invalid_argument("target batch frame index");
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (auto i : hips) center += poses.at(i).position;
  center /= static_cast<double>(hips.size());
  const bool vmap = context == TargetContext::StandaloneVmapLinux;
  // Original Linux JAX 0.9.1 vmap dot has shape [M,3*T,3]. Its
  // four-row vector loop leaves the first two output columns uncontracted;
  // the third column and scalar remainder retain sequential FMAs.
  // The emitted vector loop is profitable at 16 rows.
  const int dot_vector_end = frames * 3 >= 16 ? (frames * 3 / 4) * 4 : 0;
  // The root scatter fusion keeps a nonempty scalar epilogue, even when T
  // is divisible by four. In vector rows only Z crosses a shuffle before
  // addition, preventing contraction. The root loop threshold is 16 frames.
  const int root_vector_end = frames >= 16 ? ((frames - 1) / 4) * 4 : 0;
  std::vector<HumanPose> out;
  out.reserve(spec.size());
  for (std::size_t i = 0; i < spec.size(); ++i) {
    HumanPose t;
    for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) {
      double sum = 0.;
      for (int k = 0; k < 3; ++k) {
        if (vmap && b < 2 && frame * 3 + a < dot_vector_end)
          sum += poses[i].rotation(a, k) * spec[i].rotation_offset(k, b);
        else
          sum = std::fma(poses[i].rotation(a, k), spec[i].rotation_offset(k, b), sum);
      }
      t.rotation(a, b) = sum;
    }
    for (int k = 0; k < 3; ++k)
      t.position[k] = std::fma(s.upper, poses[i].position[k] - center[k], s.leg * center[k]);
    if (spec[i].mode == PositionMode::Root) {
      const Eigen::Vector3d offset = t.rotation * root_offset;
      for (int k = 0; k < 3; ++k)
        t.position[k] = vmap && k == 2 && frame < root_vector_end
            ? s.leg * center[k] + offset[k] : std::fma(s.leg, center[k], offset[k]);
    }
    if (spec[i].mode == PositionMode::Leg) t.position = s.leg * poses[i].position;
    t.position -= Eigen::Vector3d(0, 0, s.drop);
    out.push_back(t);
  }
  return out;
}
} // namespace htmr::emr
