#include "dataset_inputs_humoto_convert.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("full HUMOTO oracle manifest required");
    nlohmann::json j;
    std::ifstream(argv[1]) >> j;
    if (at::get_num_threads() != 16)
      throw std::runtime_error("HUMOTO requires explicit16 gate");
    htmr::emr::hoi::HumotoInputOptions o;
    o.body_models = j["body_models"].get<std::string>();
    o.mano_models = j["mano_models"].get<std::string>();
    o.fps = j["fps"];
    o.arm_ik_to_mano = j.value("arm_ik_to_mano", true);
    auto got = htmr::emr::hoi::convert_humoto_raw(j["root"].get<std::string>(),
                                                  j["sequence"], o);
    auto cache = umr::load_cache(j["reference"].get<std::string>());
    size_t total = 0, bad = 0;
    auto check = [&](at::Tensor x, std::string key) {
      at::Tensor y;
      for (auto &[k, a] : cache)
        if (k == key)
          y = umr::array_tensor(a);
      if (!y.defined() || x.numel() != y.numel())
        throw std::runtime_error(key + " dimensions");
      x = x.contiguous();
      y = y.contiguous();
      size_t b = 0;
      double error = 0;
      for (int64_t i = 0; i < x.numel(); ++i) {
        ++total;
        double a = x.data_ptr<double>()[i], e = y.data_ptr<double>()[i];
        if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(e)) {
          if (b++ < 3)
            std::cerr << key << " " << i << " " << std::hexfloat << a
                      << " != " << e << '\n';
          ++bad;
          error = std::max(error, std::abs(a - e));
        }
      }
      std::cout << key << " values=" << x.numel() << " mismatch=" << b
                << " max=" << std::defaultfloat << error << std::endl;
    };
    check(got.betas, "betas");
    check(got.mano_betas, "mano_betas");
    check(got.poses, "poses");
    check(got.translation, "trans");
    check(at::scalar_tensor(got.ground_offset, at::kDouble), "ground_offset_z");
    for (int s = 0; s < 2; ++s) {
      std::string name = s ? "left" : "right";
      check(got.hand_poses[s].select(1, 0), "mano_" + name + "_rot");
      check(got.hand_poses[s].slice(1, 1).reshape({-1, 45}),
            "mano_" + name + "_pose");
      check(got.hand_translation[s], "mano_" + name + "_trans");
    }
    std::cout << "values=" << total << " mismatches=" << bad << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
