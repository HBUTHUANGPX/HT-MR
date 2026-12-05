#include "registry.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>
namespace fs = std::filesystem;
void require(bool value, const char *message) {
  if (!value)
    throw std::runtime_error(message);
}
int main(int argc, char **argv) {
  try {
    require(argc == 2, "package root required");
    auto r = htmr::emr::emr_roots(argv[1]);
    require(htmr::emr::registered_dataset_manifests().size() == 12,
            "dataset registry");
    require(htmr::emr::registered_benchmarks().size() == 10,
            "benchmark registry");
    for (auto &x : htmr::emr::registered_dataset_manifests())
      require(fs::exists(htmr::emr::dataset_manifest(r, x)), "dataset missing");
    for (auto &x : htmr::emr::registered_benchmarks())
      require(fs::exists(htmr::emr::benchmark_config(r, x)),
              "benchmark missing");
    char pattern[] = "/tmp/htmr-registry-XXXXXX";
    auto temp = mkdtemp(pattern);
    require(temp, "temporary directory");
    struct Cleanup {
      fs::path p;
      ~Cleanup() {
        std::error_code ec;
        fs::remove_all(p, ec);
      }
    } cleanup{temp};
    r.data = temp;
    auto dataset = r.data / "datasets/hoi/source.npz";
    auto raw = r.data / "raw_datasets/locomotion/source.npz";
    fs::create_directories(dataset.parent_path());
    fs::create_directories(raw.parent_path());
    std::ofstream(dataset).put('d');
    std::ofstream(raw).put('r');
    require(htmr::emr::resolve_emr_data(r, "source.npz") == dataset,
            "all processed datasets must precede all raw datasets");
    auto direct = r.data / "source.npz";
    std::ofstream(direct).put('x');
    require(htmr::emr::resolve_emr_data(r, "source.npz") == direct,
            "direct source precedence");
    require(htmr::emr::resolve_emr_data(r, "/missing/source.npz") ==
                "/missing/source.npz",
            "absolute source");
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
