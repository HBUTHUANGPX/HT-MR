#include "dataset_inputs.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("fixture root required");
    std::filesystem::path root = argv[1];
    nlohmann::json j;
    std::ifstream(root / "arctic-raw-original.json") >> j;
    auto hands = arctic_raw_hands(
        root / "synthetic-arctic/raw_seqs/s01/box_use_01.mano.npy",
        root / "synthetic-mano", {1, 3, 5, 7});
    size_t count = 0, mismatch = 0;
    for (int side = 0; side < 2; ++side) {
      auto &h = hands[side];
      auto ref = j[side ? "left" : "right"];
      // Compare in original episode coordinates; native world left is
      // unmirrored.
      if (h.world.vertices.size() != ref["vertices"].size())
        throw std::runtime_error("raw hand frame count mismatch");
      for (size_t t = 0; t < h.world.vertices.size(); ++t)
        for (int kind = 0; kind < 2; ++kind) {
          auto pts = kind ? Points(h.world.keypoints[t].begin(),
                                   h.world.keypoints[t].end())
                          : h.world.vertices[t];
          auto expected = ref[kind ? "keypoints" : "vertices"][t];
          if (pts.size() != expected.size())
            throw std::runtime_error("raw hand vertex/keypoint count mismatch");
          for (size_t v = 0; v < pts.size(); ++v)
            for (int d = 0; d < 3; ++d) {
              double a = pts[v][d], b = expected[v][d];
              if (side && d == 0)
                b = -b;
              ++count;
              if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
                if (mismatch++ < 4)
                  std::cerr << side << " " << t << " " << v << " " << d << " "
                            << std::hexfloat << a << " != " << b << "\n";
              }
            }
        }
    }
    std::cout << count << " compared, " << mismatch << " mismatches\n";
    return mismatch ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
