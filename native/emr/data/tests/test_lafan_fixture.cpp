// Optional external oracle fixture test: BVH_DIR MODEL_ROOT ORACLE_DIR OUT_DIR
// MODE.
#include "lafan.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <stdexcept>

auto fields(const std::filesystem::path &path) {
  std::map<std::string, umr::Array> result;
  for (auto &[name, array] : umr::load_cache(path))
    result.emplace(name, umr::contiguous_array(array));
  return result;
}
int main(int argc, char **argv) {
  try {
    if (argc != 6)
      throw std::runtime_error(
          "expected BVH_DIR MODEL_ROOT ORACLE_DIR OUT_DIR MODE");
    std::vector<std::string> args{"lafan1-to-smplx",
                                  "--bvh-dir",
                                  argv[1],
                                  "--body-model-root",
                                  argv[2],
                                  "--out-dir",
                                  argv[4],
                                  "--ground-align",
                                  argv[5]};
    std::vector<char *> pointers;
    for (auto &arg : args)
      pointers.push_back(arg.data());
    if (htmr::emr::data::lafan_main(pointers.size(), pointers.data()) != 0)
      throw std::runtime_error("conversion failed");
    size_t clips = 0;
    for (auto &entry : std::filesystem::directory_iterator(argv[3])) {
      if (entry.path().extension() != ".npz")
        continue;
      ++clips;
      auto expected = fields(entry.path());
      auto actual =
          fields(std::filesystem::path(argv[4]) / entry.path().filename());
      if (expected.size() != actual.size())
        throw std::runtime_error("field count mismatch");
      for (auto &[name, x] : expected) {
        const auto &y = actual.at(name);
        if (x.shape != y.shape)
          throw std::runtime_error(name + ": shape mismatch");
        if (x.dtype.find('U') != std::string::npos) {
          auto a = umr::unicode_scalar_text(x), b = umr::unicode_scalar_text(y);
          if (name == "converter") {
            auto ja = nlohmann::json::parse(a), jb = nlohmann::json::parse(b);
            ja.erase("wall_s");
            jb.erase("wall_s");
            if (ja != jb)
              throw std::runtime_error("converter metadata mismatch");
          } else if (a != b)
            throw std::runtime_error(name + ": text mismatch");
          continue;
        }
        if (x.dtype != y.dtype || x.nbytes != y.nbytes)
          throw std::runtime_error(name + ": dtype mismatch");
        // This CPU fixture currently agrees bit for bit. Keep a strict
        // regression.
        if (std::memcmp(x.data, y.data, x.nbytes) != 0)
          throw std::runtime_error(name + ": numeric bytes mismatch");
      }
    }
    if (!clips)
      throw std::runtime_error("empty oracle fixture");
    std::cout << clips << " Lafan oracle clips matched\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
