#include "umr/array.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <stdexcept>

int main(int argc, char** argv) {
  try {
    if (argc != 5) throw std::runtime_error("usage: full_qpos_reference ORIGINAL NATIVE FRAMES DOFS");
    const auto frames = std::stoull(argv[3]), dofs = std::stoull(argv[4]);
    const std::set<std::string> fields{"qpos", "frame_ids", "fps"};
    std::map<std::string, umr::Array> original, native;
    for (auto& [k, v] : umr::load_cache_fields(argv[1], fields)) original.emplace(k, v);
    for (auto& [k, v] : umr::load_cache_fields(argv[2], fields)) native.emplace(k, v);
    size_t different = 0;
    for (const auto& key : fields) {
      auto a = umr::contiguous_array(original.at(key));
      auto b = umr::contiguous_array(native.at(key));
      if (a.dtype != b.dtype || a.shape != b.shape || a.nbytes != b.nbytes)
        throw std::runtime_error(key + " schema differs");
      if (key == "qpos" && (a.shape != std::vector<size_t>{frames, dofs} || a.dtype != "<f4"))
        throw std::runtime_error("expected complete float32 qpos trajectory");
      if (key == "frame_ids") {
        if (a.shape != std::vector<size_t>{frames} || a.dtype != "<i4")
          throw std::runtime_error("expected complete int32 frame IDs");
        for (size_t i = 0; i < frames; ++i) {
          int32_t x, y;
          std::memcpy(&x, a.data + i * sizeof(x), sizeof(x));
          std::memcpy(&y, b.data + i * sizeof(y), sizeof(y));
          if (x != static_cast<int32_t>(i) || y != x)
            throw std::runtime_error("source frames omitted, reordered or downsampled");
        }
      }
      size_t bad = 0;
      for (size_t i = 0; i < a.nbytes / a.itemsize; ++i) {
        if (key == "qpos") {
          float x, y;
          std::memcpy(&x, a.data + i * a.itemsize, sizeof(x));
          std::memcpy(&y, b.data + i * b.itemsize, sizeof(y));
          if (!std::isfinite(x) || !std::isfinite(y)) throw std::runtime_error("nonfinite qpos");
        }
        if (std::memcmp(a.data + i * a.itemsize, b.data + i * b.itemsize, a.itemsize)) {
          if (!bad) std::cerr << key << " first_different_element=" << i << '\n';
          ++bad;
        }
      }
      std::cout << key << " values=" << a.nbytes / a.itemsize << " bit_mismatches=" << bad << '\n';
      different += bad;
    }
    return different ? 1 : 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
