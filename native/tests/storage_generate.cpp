#include "umr/array.hpp"
#include <cstring>
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 2)
    return 2;
  std::vector<std::byte> bytes(6 * sizeof(double));
  double data[] = {0., -0., 1.5, 2., 3., 4.};
  std::memcpy(bytes.data(), data, sizeof(data));
  auto a = umr::make_array("<f8", {2, 3}, false, std::move(bytes));
  umr::save_cache(argv[1], {{"generated", a}}, true);
  return 0;
}
