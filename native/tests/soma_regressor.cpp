#include "umr/soma_regressor.hpp"
#include "umr/smplx.hpp"
#include "umr/test_thread_profile.hpp"
int main(int argc, char **argv) {
  if (argc != 4)
    return 2;
  umr::test::require_ambient16(__FILE__);
  if (std::getenv("UMR_REGRESSOR_DIAGNOSTIC_DETERMINISTIC"))
    at::globalContext().setDeterministicAlgorithms(true, false);
  at::Device d(argv[1]);
  auto arrays = umr::load_cache(argv[2]);
  std::map<std::string, umr::Array> a(arrays.begin(), arrays.end());
  auto get = [&](auto k) { return umr::array_tensor(a.at(k)).to(d); };
  umr::SomaJointRegressor r(get("parents"), get("bind"), get("vertices"),
                            get("weights"), get("exclude"));
  auto m = r.matrix();
  umr::save_cache(argv[3],
                  {{"positions", umr::tensor_array(r.forward(get("deformed")))},
                   {"mask", umr::tensor_array(r.mask())},
                   {"crow", umr::tensor_array(m.crow_indices())},
                   {"cols", umr::tensor_array(m.col_indices())},
                   {"values", umr::tensor_array(m.values())}});
}
