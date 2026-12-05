#include "grab_body.hpp"
#include "reference_comparison.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
using Json = nlohmann::json;
at::Tensor field(const umr::Cache &c, const std::string &key) {
  for (auto &[n, a] : c)
    if (n == key)
      return umr::array_tensor(a).to(at::kDouble).contiguous();
  throw std::runtime_error("missing " + key);
}
int main(int argc, char **argv) {
  try {
    if (argc < 3)
      throw std::runtime_error("usage: fixture-root model-root [--exact]");
    at::set_num_threads(16);
    bool exact = argc > 3 && std::string(argv[3]) == "--exact";
    std::filesystem::path root = argv[1];
    Json j;
    std::ifstream(root / "manifest.json") >> j;
    test::Comparison compare;
    bool formula = true;
    auto add = [&](double a, double b) {
      compare.observe(a, b);
      formula &=
          std::isfinite(a) && std::abs(a - b) <= 1e-12 + 1e-12 * std::abs(b);
    };
    for (auto &c : j["cases"]) {
      std::string name = c["name"];
      std::optional<double> fps;
      if (!c["fps"].is_null())
        fps = c["fps"].get<double>();
      auto p = read_grab_body("s1/" + name, root, fps);
      auto expected = umr::load_cache(root / (name + "_expected.npz"));
      auto matrix = [&](const auto &m, const std::string &key) {
        auto e = field(expected, key);
        if (e.dim() != 2 || m.rows() != e.size(0) || m.cols() != e.size(1))
          throw std::runtime_error("shape " + key);
        for (int r = 0; r < m.rows(); ++r)
          for (int d = 0; d < m.cols(); ++d)
            add(m(r, d), e.data_ptr<double>()[r * m.cols() + d]);
      };
      matrix(p.poses, "poses");
      matrix(p.translation, "translation");
      auto templ = umr::array_tensor(*p.template_vertices)
                       .to(at::kDouble)
                       .contiguous(),
           et = field(expected, "template");
      if (templ.sizes() != et.sizes())
        throw std::runtime_error("template shape");
      for (int64_t i = 0; i < templ.numel(); ++i)
        add(templ.data_ptr<double>()[i], et.data_ptr<double>()[i]);
      if (p.flat_hand_mean != true || p.gender != "neutral" ||
          p.betas.size() != 0 || p.floor_z != 0 ||
          Json::parse(p.meta.json()) != c["meta"])
        throw std::runtime_error("GRAB semantics/meta mismatch");
      if (p.expression.has_value() != c["expression"].get<bool>())
        throw std::runtime_error("expression presence");
      if (p.expression) {
        auto e = field(expected, "expression"),
             a = umr::array_tensor(*p.expression).contiguous();
        if (a.sizes() != e.sizes())
          throw std::runtime_error("expression shape");
        for (int64_t i = 0; i < e.numel(); ++i)
          add(a.data_ptr<double>()[i], e.data_ptr<double>()[i]);
      }
      auto body = load_grab_body("s1/" + name, root, fps, argv[2]);
      auto positions = field(expected, "positions"),
           rot = field(expected, "rotations"),
           rest = field(expected, "rest_positions"),
           up = field(expected, "rest_up");
      if (body.positions.size() * 3 != size_t(positions.numel()) ||
          body.rotations.size() * 9 != size_t(rot.numel()))
        throw std::runtime_error("FK frame shape");
      for (size_t i = 0; i < body.positions.size(); ++i)
        for (int d = 0; d < 3; ++d)
          add(body.positions[i][d], positions.data_ptr<double>()[i * 3 + d]);
      for (size_t i = 0; i < body.rotations.size(); ++i)
        for (int r = 0; r < 3; ++r)
          for (int d = 0; d < 3; ++d)
            add(body.rotations[i](r, d),
                rot.data_ptr<double>()[i * 9 + r * 3 + d]);
      for (size_t i = 0; i < body.rest_positions.size(); ++i)
        for (int d = 0; d < 3; ++d)
          add(body.rest_positions[i][d], rest.data_ptr<double>()[i * 3 + d]);
      for (int d = 0; d < 3; ++d)
        add(body.rest_up[d], up.data_ptr<double>()[d]);
      add(body.rest_ground, field(expected, "rest_ground").item<double>());
      add(body.fps, field(expected, "fps").item<double>());
    }
    for (double fps : {0., -1., 31., double(NAN)}) {
      bool rejected = false;
      try {
        read_grab_body("s1/stride", root, fps);
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error("invalid fps accepted");
    }
    bool rejected = false;
    try {
      read_grab_body("../outside", root);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    if (!rejected)
      throw std::runtime_error("outside path accepted");
    std::cout << "GRAB schema + real neutral FK values=" << compare.compared
              << " different_values=" << compare.differing_values
              << " different_bytes=" << compare.differing_bytes
              << " max_abs=" << compare.max_abs << '\n';
    return (exact ? compare.differing_bytes || compare.nonfinite : !formula)
               ? 1
               : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
