#include "grab_body.hpp"
#include "emr/locomotion/batch.hpp"
#include "umr/array.hpp"
#include <bit>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

// Constructed GRAB input, three frames; not a full real-capture acceptance gate.
int main(int argc, char **argv) {
  try {
    using namespace htmr::emr;
    if (argc != 5)
      throw std::runtime_error("usage: test REPO GRAB_ROOT MODEL_ROOT ORIGINAL_Q_NPY");
    const auto expected = umr::contiguous_array(umr::read_npy(argv[4]));
    if (std::endian::native != std::endian::little || expected.dtype != "<f8" ||
        expected.shape != std::vector<size_t>{3, 36})
      throw std::runtime_error("expected original little-endian float64 GRAB3 q");
    RunnerOptions options;
    options.repository_root = argv[1];
    const LocomotionRunner runner(options);
    const auto motion = hoi::load_grab_body("s1/all", argv[2], 30., argv[3]).slice(0, 3);
    if (motion.num_frames() != 3 || motion.fps != 30. ||
        runner.settings(motion.fps).profile != EngineProfile::WholeOfflineLinuxX64)
      throw std::runtime_error("GRAB3 requires verified whole-Offline profile");
    const auto results = retarget_many(runner, {motion}, 1, 8);
    const auto &q = results.at(0).q;
    if (q.rows() != 3 || q.cols() != 36 || !q.allFinite())
      throw std::runtime_error("GRAB3 trajectory dimensions/nonfinite values");
    size_t differences = 0;
    for (int t = 0; t < 3; ++t)
      for (int j = 0; j < 36; ++j) {
        double reference;
        std::memcpy(&reference, expected.data + (t * 36 + j) * sizeof(double), sizeof(double));
        if (!std::isfinite(reference)) throw std::runtime_error("nonfinite reference");
        if (std::bit_cast<uint64_t>(q(t, j)) != std::bit_cast<uint64_t>(reference)) {
          if (!differences) std::cerr << "first difference frame=" << t << " coordinate=" << j << '\n';
          ++differences;
        }
      }
    std::cout << "3 constructed GRAB frames, 108 doubles, differences=" << differences << '\n';
    return differences ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
