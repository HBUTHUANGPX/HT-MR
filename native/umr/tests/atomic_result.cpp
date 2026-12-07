#include "umr/pickle.hpp"
#include <cstring>
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 2)
    return 2;
  try {
    std::vector<std::byte> q(24), ids(8);
    float values[6] = {1, 2, 3, 4, 5, 6};
    int frames[2] = {0, 1};
    std::memcpy(q.data(), values, 24);
    std::memcpy(ids.data(), frames, 8);
    umr::Cache result{
        {"qpos", umr::make_array("<f4", {2, 3}, false, std::move(q))},
        {"frame_ids", umr::make_array("<i4", {2}, false, std::move(ids))},
        {"names", umr::object_string_array({"robot"})}};
    umr::publish_result_npz(argv[1], result, true);
    unsigned checks = 0;
    const std::function<void()> interrupt_after_staging = [&] {
      if (++checks == 2)
        throw std::runtime_error("interrupt before rename");
    };
    result.clear();
    result.emplace_back("names", umr::object_string_array({"cancelled"}));
    bool cancelled = false;
    try {
      umr::publish_result_npz(argv[1], result, true, &interrupt_after_staging);
    } catch (const std::runtime_error &e) {
      cancelled = std::string(e.what()) == "interrupt before rename";
    }
    if (!cancelled || umr::load_cache_fields(argv[1], {"qpos"}).empty())
      throw std::runtime_error("cancelled publication replaced the previous result");
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
