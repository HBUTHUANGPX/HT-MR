#include "umr/test_thread_profile.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <iostream>
#include <map>
int main(int argc, char **argv) try {
  if (argc != 5 && argc != 6)
    return 2;
  umr::test::require_ambient16(__FILE__);
  std::map<std::string, umr::Array> a;
  for (auto &[k, v] : umr::load_cache(argv[2]))
    a[k] = v;
  umr::SmplxModel model(argv[1], at::Device(argv[4]), "neutral",
                        argc == 6 ? argv[5] : "smplx");
  auto output = model.forward(umr::array_tensor(a.at("betas")),
                              umr::array_tensor(a.at("pose")),
                              umr::array_tensor(a.at("trans")));
  umr::save_cache(argv[3], {{"vertices", umr::tensor_array(output.vertices)},
                            {"joints", umr::tensor_array(output.joints)}});
} catch (const std::exception &error) {
  std::cerr << error.what() << "\n";
  return 1;
}
