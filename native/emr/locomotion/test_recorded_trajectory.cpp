#include "batch.hpp"
#include "motion.hpp"
#include "umr/array.hpp"
#include <bit>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) { try {
  using namespace htmr::emr;
  if (argc != 5 && argc != 6) throw std::runtime_error("usage: test REPO MOTION MODEL_ROOT ORIGINAL_Q_NPY [CONFIG]");
  const auto expected = umr::contiguous_array(umr::read_npy(argv[4]));
  if (std::endian::native != std::endian::little || expected.dtype != "<f8" ||
      expected.shape != std::vector<size_t>{3945, 36})
    throw std::runtime_error("expected complete little-endian float64 dance3945 reference");
  RunnerOptions options;
  options.repository_root = argv[1];
  if (argc == 6) options.config = argv[5];
  const LocomotionRunner runner(options);
  const auto motion = load_motion_npz(argv[2], argv[3], {}, argv[1]);
  if (motion.num_frames() != 3945 || motion.fps != 30. ||
      runner.settings(motion.fps).profile != EngineProfile::WholeOfflineLinuxX64)
    throw std::runtime_error("recorded trajectory requires verified full-motion profile");
  const auto results = retarget_many(runner, {motion});
  const auto& q = results.at(0).q;
  if (q.rows() != 3945 || q.cols() != 36 || !q.allFinite())
    throw std::runtime_error("trajectory dimensions/nonfinite values");
  size_t differences = 0, frames = 0;
  double maximum = 0.;
  for (int t = 0; t < q.rows(); ++t) {
    bool different = false;
    for (int j = 0; j < q.cols(); ++j) {
      double ref;
      std::memcpy(&ref, expected.data + (t * 36 + j) * sizeof(double), sizeof(double));
      if (!std::isfinite(ref)) throw std::runtime_error("nonfinite original reference");
      if (std::bit_cast<uint64_t>(q(t,j)) != std::bit_cast<uint64_t>(ref)) {
        if (!differences) std::cerr << "first difference frame=" << t << " coordinate=" << j << '\n';
        ++differences;
        different = true;
        maximum = std::max(maximum, std::abs(q(t,j) - ref));
      }
    }
    frames += different;
  }
  std::cout << "3945 frames, 142020 doubles, differing_values=" << differences
            << " differing_frames=" << frames << " max_abs=" << maximum << '\n';
  return differences ? 1 : 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
