#include "mano.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
namespace {
at::Tensor field(const umr::Cache &c, const std::string &k) {
  for (auto &[n, a] : c)
    if (n == k)
      return umr::array_tensor(a).to(at::kDouble).contiguous();
  throw std::runtime_error("missing " + k);
}
ManoMatrix matrix(const umr::Cache &c, const char *k) {
  auto t = field(c, k);
  if (t.dim() != 2)
    throw std::runtime_error("matrix shape");
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
struct Check {
  size_t values = 0, different = 0, bytes = 0;
  double maximum = 0;
  bool formula = true;
  void add(double a, double b) {
    ++values;
    different += std::memcmp(&a, &b, 8) != 0;
    for (int i = 0; i < 8; ++i)
      bytes += reinterpret_cast<unsigned char *>(&a)[i] !=
               reinterpret_cast<unsigned char *>(&b)[i];
    double e = std::abs(a - b);
    maximum = std::max(maximum, e);
    formula &= std::isfinite(a) && e <= 1e-12 + 1e-12 * std::abs(b);
  }
  void points(const Points &p, const double *r) {
    for (auto &v : p)
      for (int j = 0; j < 3; ++j)
        add(v[j], *r++);
  }
};
} // namespace
int main(int argc, char **argv) {
  try {
    if (argc < 2)
      throw std::runtime_error("usage: fixture-directory [--exact]");
    bool exact = argc > 2 && std::string(argv[2]) == "--exact";
    std::filesystem::path root = argv[1];
    nlohmann::json manifest;
    std::ifstream(root / "manifest.json") >> manifest;
    Check total;
    for (auto &c : manifest["cases"]) {
      std::string name = c["name"];
      auto data = umr::load_cache(root / (name + ".npz"));
      ManoOptions opt;
      opt.precision = ManoPrecision::Float64;
      opt.flat_hand_mean = c["flat"];
      opt.use_pca = c["pca"];
      opt.num_pca_components = c["components"];
      if (c["template"].get<bool>())
        opt.template_vertices = matrix(data, "template");
      NativeManoModel model(root / c["model"].get<std::string>(), opt);
      ManoParameters params{matrix(data, "global_orient"),
                            matrix(data, "hand_pose"), matrix(data, "betas"),
                            matrix(data, "translation")};
      auto output = model.forward(params);
      auto v = field(data, "vertices"), k = field(data, "keypoints");
      Check check;
      for (size_t t = 0; t < output.vertices.size(); ++t) {
        check.points(output.vertices[t],
                     v.data_ptr<double>() + t * v.size(1) * 3);
        for (size_t q = 0; q < 21; ++q)
          for (int d = 0; d < 3; ++d)
            check.add(output.keypoints[t][q][d],
                      k.data_ptr<double>()[t * 63 + q * 3 + d]);
      }
      auto rest = model.flat_rest(params.betas);
      auto rv = field(data, "rest_vertices"),
           rk = field(data, "rest_keypoints");
      check.points(rest.vertices, rv.data_ptr<double>());
      for (int q = 0; q < 21; ++q)
        for (int d = 0; d < 3; ++d)
          check.add(rest.keypoints[q][d], rk.data_ptr<double>()[q * 3 + d]);
      auto shaped = model.shaped_template(params.betas);
      auto expected = field(data, "shaped_template");
      for (int i = 0; i < shaped.size(); ++i)
        check.add(shaped.data()[i], expected.data_ptr<double>()[i]);
      auto parts = field(data, "parts"), faces = field(data, "faces");
      for (size_t i = 0; i < output.skinning_part.size(); ++i)
        if (output.skinning_part[i] != parts.data_ptr<double>()[i])
          throw std::runtime_error("part mismatch");
      for (size_t i = 0; i < output.faces.size(); ++i)
        for (int d = 0; d < 3; ++d)
          if (output.faces[i][d] != faces.data_ptr<double>()[i * 3 + d])
            throw std::runtime_error("face mismatch");
      // Reject incompatible shapes before calling ATen, with no silent
      // crop/padding.
      auto invalid = params;
      invalid.hand_pose.resize(params.hand_pose.rows(),
                               params.hand_pose.cols() - 1);
      bool rejected = false;
      try {
        model.forward(invalid);
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error("invalid pose accepted");
      invalid = params;
      invalid.global_orient(0, 0) = NAN;
      rejected = false;
      try {
        model.forward(invalid);
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error("nonfinite pose accepted");
      std::cout << name << " values=" << check.values
                << " different_values=" << check.different
                << " different_bytes=" << check.bytes
                << " max_abs=" << std::scientific << check.maximum << "\n";
      total.values += check.values;
      total.different += check.different;
      total.bytes += check.bytes;
      total.maximum = std::max(total.maximum, check.maximum);
      total.formula &= check.formula;
    }
    std::cout << "TOTAL values=" << total.values
              << " different_values=" << total.different
              << " different_bytes=" << total.bytes
              << " max_abs=" << total.maximum << "\n";
    return (exact ? total.bytes != 0 : !total.formula) ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
