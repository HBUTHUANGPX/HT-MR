#include "dataset_inputs_humoto_model.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <torch/csrc/autograd/autograd.h>
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("model oracle manifest required");
    std::filesystem::path manifest = argv[1];
    nlohmann::json ref;
    std::ifstream(manifest) >> ref;
    if (at::get_num_threads() != 16)
      throw std::runtime_error("explicit 16 thread model gate");
    size_t total = 0, bad = 0;
    for (auto &c : ref["cases"]) {
      htmr::emr::hoi::DatasetHumotoModel model(c["model"].get<std::string>(),
                                               c["body"]);
      auto cache = umr::load_cache(manifest.parent_path() /
                                   c["file"].get<std::string>());
      auto get = [&](std::string key) {
        for (auto &[k, a] : cache)
          if (k == key)
            return umr::array_tensor(a);
        throw std::runtime_error(key);
      };
      if (ref.value("fit", false)) {
        auto got = model.fit(get("target")).contiguous(),
             expected = get("beta").contiguous();
        if (got.sizes() != expected.sizes())
          throw std::runtime_error("fit dimensions");
        size_t nbad = 0;
        for (int64_t i = 0; i < got.numel(); ++i) {
          ++total;
          auto a = got.data_ptr<double>()[i],
               b = expected.data_ptr<double>()[i];
          if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
            ++nbad;
            ++bad;
            std::cerr << c["file"] << " beta " << i << " " << std::hexfloat << a
                      << " != " << b << '\n';
          }
        }
        std::cout << c["file"] << " fit mismatch=" << nbad << '\n';
        continue;
      }
      auto beta = get("beta");
      beta.set_requires_grad(true);
      auto [v, j] = model.forward(beta, get("pose"), get("trans"));
      auto loss = v.square().sum() + j.square().sum();
      torch::autograd::backward({loss});
      auto check = [&](at::Tensor actual, std::string key) {
        auto expected = get(key).contiguous();
        actual = actual.contiguous();
        if (actual.sizes() != expected.sizes())
          throw std::runtime_error(key + " shape");
        size_t local = 0;
        for (int64_t i = 0; i < actual.numel(); ++i) {
          ++total;
          auto a = actual.data_ptr<double>()[i],
               b = expected.data_ptr<double>()[i];
          if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
            if (local++ < 2)
              std::cerr << c["file"] << " " << key << " " << i << " "
                        << std::hexfloat << a << " != " << b << '\n';
            ++bad;
          }
        }
        std::cout << c["file"] << " " << key << " count=" << actual.numel()
                  << " mismatch=" << local << '\n';
      };
      check(v, "vertices");
      check(j, "joints");
      check(loss, "loss");
      check(beta.grad(), "gradient");
    }
    std::cout << "values=" << total << " mismatches=" << bad << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
