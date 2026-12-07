// Original raw-loader fixtures, not a second native contact generation.
#include "emr/human/numeric.hpp"
#include "umr/value.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <map>
using Arrays = std::map<std::string, umr::Array>;
Arrays load(const std::filesystem::path &path) {
  Arrays out;
  for (auto &[key, value] : umr::load_cache(path))
    out.emplace(key, umr::contiguous_array(value));
  return out;
}
int main(int argc, char **argv) { try {
  if (argc != 4) throw std::invalid_argument("expected ORIGINAL_REFERENCE_DIR CLI_OUTPUT_DIR fast|keypoints");
  const std::string variant = argv[3], method = variant == "keypoints" ? "interaction_mesh" : variant;
  if (variant != "keypoints" && variant != "fast") throw std::invalid_argument("unsupported acceptance variant");
  size_t total = 0, bad = 0;
  for (const std::string side : {"right", "left"}) {
    const auto original = load(std::filesystem::path(argv[1]) / (side + "-original-stages.npz"));
    const auto actual = load(std::filesystem::path(argv[2]) / ("box_use_01_" + side + ".npz"));
    const auto &reference = original.at("anchors");
    if (reference.shape != std::vector<size_t>{9,18,8}) throw std::runtime_error("original anchors shape");
    auto num = [&](const umr::Array &a, size_t i) { return htmr::emr::detail::numeric_value(a, i); };
    if (!actual.at("anchors_fps").shape.empty() || num(actual.at("anchors_fps"), 0) != 30.)
      throw std::runtime_error("CLI fps mismatch (requires full9 fps30)");
    const auto &q = actual.at("q_" + method);
    if (q.shape.size() != 2 || q.shape[0] != 9 || q.shape[1] < 6) throw std::runtime_error("CLI trajectory shape");
    for (size_t i = 0; i < q.shape[0] * q.shape[1]; ++i)
      if (!std::isfinite(num(q, i))) throw std::runtime_error("nonfinite CLI q");
    size_t active = 0;
    for (const std::string field : {"c", "d", "F", "active"}) {
      const auto &a = actual.at("anchors_" + field);
      const bool vector = field == "c" || field == "d";
      const auto shape = vector ? std::vector<size_t>{9,18,3} : std::vector<size_t>{9,18};
      if (a.shape != shape) throw std::runtime_error("CLI anchors shape: " + field);
      const size_t width = vector ? 3 : 1, offset = field == "c" ? 0 : field == "d" ? 3 : field == "F" ? 6 : 7;
      size_t field_bad = 0;
      for (size_t i = 0; i < 162; ++i) for (size_t j = 0; j < width; ++j) {
        const double x = num(reference, i * 8 + offset + j), y = num(a, i * width + j);
        ++total;
        field_bad += std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y);
        if (field == "active") active += y != 0;
      }
      bad += field_bad;
      std::cout << variant << ' ' << side << ' ' << field << " values=" << 162*width << " bit_mismatch=" << field_bad << '\n';
    }
    if (active != (side == "left" ? 143U : 121U)) throw std::runtime_error("CLI original active count mismatch");
    // Require production metrics to exist with the same frame/contact grain.
    const auto file = std::filesystem::path(argv[2]) / ("box_use_01_" + side + ".metrics.json");
    std::ifstream stream(file);
    if (!stream) throw std::runtime_error("missing production metrics");
    const auto metrics = umr::parse_json(std::string(std::istreambuf_iterator<char>(stream), {}));
    const auto *summary = metrics.find("summary");
    if (!summary) throw std::runtime_error("null/missing production summary");
    auto integer = [&](const char *key) {
      const auto *v = summary->find(key);
      if (!v || v->kind != umr::Value::Kind::Integer) throw std::runtime_error("invalid metric count");
      return std::stoull(v->text);
    };
    if (integer("n_frames") != 9 || integer("n_anchor_frames") != active)
      throw std::runtime_error("production metrics contact/frame count mismatch");
    std::cout << variant << ' ' << side << " active=" << active << " established=" << integer("n_established") << '\n';
  }
  if (total != 2592) throw std::runtime_error("incomplete CLI anchor comparison");
  std::cout << "TOTAL values=" << total << " bit_mismatch=" << bad << '\n';
  return bad ? 1 : 0;
} catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 2; } }
