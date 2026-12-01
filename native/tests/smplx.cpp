#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <map>
int main(int argc, char **argv) {
  if (argc != 5)
    return 2;
  at::set_num_threads(1);
  std::map<std::string, umr::Array> a;
  for (auto &[k, v] : umr::load_cache(argv[2]))
    a[k] = v;
  umr::SmplxModel model(argv[1], at::Device(argv[4]));
  auto output = model.forward(umr::array_tensor(a.at("betas")),
                              umr::array_tensor(a.at("pose")),
                              umr::array_tensor(a.at("trans")));
  umr::save_cache(argv[3], {{"vertices", umr::tensor_array(output.vertices)},
                            {"joints", umr::tensor_array(output.joints)}});
}
