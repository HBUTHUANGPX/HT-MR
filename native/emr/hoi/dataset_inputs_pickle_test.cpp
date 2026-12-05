#include "dataset_inputs_pickle.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("pickle oracle directory required");
    std::filesystem::path root = argv[1];
    size_t bytes = 0, arrays = 0;
    for (int protocol : {4}) {
      auto p = read_dataset_pickle(
          root / ("annotation" + std::to_string(protocol) + ".pkl"));
      nlohmann::json keys;
      std::ifstream(root /
                    ("annotation" + std::to_string(protocol) + ".json")) >>
          keys;
      for (auto &key : keys) {
        auto name = key.get<std::string>();
        auto v = p->find(name);
        auto view = umr::read_npy(root / (name + ".npy"));
        view.fortran = false;
        auto expected = umr::contiguous_array(view);
        if (!v || !v->array)
          throw std::runtime_error("missing decoded array " + name);
        auto &actual = *v->array;
        if (actual.dtype != expected.dtype || actual.shape != expected.shape ||
            actual.nbytes != expected.nbytes ||
            (actual.nbytes &&
             std::memcmp(actual.data, expected.data, actual.nbytes)))
          throw std::runtime_error("Torch/NumPy raw array mismatch " + name);
        ++arrays;
        bytes += actual.nbytes;
      }
    }
    auto frame_keys = read_dataset_pickle(root / "frame-keys.pkl");
    if (frame_keys->entries.size() != 7)
      throw std::runtime_error(
          "distinct scalar/tuple dictionary keys collapsed");
    const char *values[] = {"first",     "second",    "third",    "float-one",
                            "float-two", "tuple-one", "tuple-two"};
    for (size_t i = 0; i < 7; ++i)
      if (frame_keys->entries[i].second->text != values[i])
        throw std::runtime_error("dictionary key order/value mismatch");
    for (auto name : {"forbidden.pkl", "truncated.pkl", "annotation2.pkl",
                      "annotation5.pkl"}) {
      bool rejected = false;
      try {
        read_dataset_pickle(root / name);
      } catch (const std::exception &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error(std::string("restricted reader accepted ") +
                                 name);
    }
    std::cout << arrays << " arrays, " << bytes
              << " bytes exact; forbidden/truncated/protocol2 rejected\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
