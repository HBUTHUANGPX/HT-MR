#include "registry.hpp"
#include <cassert>
#include <filesystem>
int main(int argc,char**argv){assert(argc==2);auto r=htmr::emr::emr_roots(argv[1]);assert(htmr::emr::registered_dataset_manifests().size()==12);assert(htmr::emr::registered_benchmarks().size()==10);for(auto&x:htmr::emr::registered_dataset_manifests())assert(std::filesystem::exists(htmr::emr::dataset_manifest(r,x)));for(auto&x:htmr::emr::registered_benchmarks())assert(std::filesystem::exists(htmr::emr::benchmark_config(r,x)));}
