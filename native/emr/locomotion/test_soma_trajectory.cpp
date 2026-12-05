#include "batch.hpp"
#include "motion.hpp"
#include "umr/array.hpp"
#include <bit>
#include <cmath>
#include <cstring>
#include <iostream>

int main(int argc, char **argv) {
  try {
    using namespace htmr::emr;
    if (argc != 3) throw std::runtime_error("usage: test REPO ORIGINAL_Q");
    const auto expected = umr::contiguous_array(umr::read_npy(argv[2]));
    if (std::endian::native != std::endian::little || expected.dtype != "<f8" ||
        (expected.shape != std::vector<size_t>{3,36} && expected.shape != std::vector<size_t>{100,36}))
      throw std::runtime_error("invalid SOMA reference");
    const int frame_count = static_cast<int>(expected.shape[0]);
    RunnerOptions options;
    options.repository_root = argv[1];
    options.human_model = "soma";
    LocomotionRunner runner(options);
    auto motion = load_motion_npz(options.repository_root / "native/emr/human/fixtures/soma-random.npz").slice(0,frame_count);
    const auto result = retarget_many(runner, {motion}, 1, 128);
    const auto &q = result.at(0).q;
    if (q.rows()!=frame_count || q.cols()!=36 || !q.allFinite())
      throw std::runtime_error("invalid SOMA output");
    size_t different=0;
    for (int t=0;t<frame_count;++t) for(int j=0;j<36;++j) {
      double ref;
      std::memcpy(&ref, expected.data+(t*36+j)*sizeof(double), sizeof(double));
      if (!std::isfinite(ref)) throw std::runtime_error("nonfinite reference");
      different += std::bit_cast<uint64_t>(q(t,j)) != std::bit_cast<uint64_t>(ref);
    }
    std::cout << "SOMA " << frame_count << " frames, " << q.size() << " doubles, differences=" << different << '\n';
    return different ? 1 : 0;
  } catch(const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
