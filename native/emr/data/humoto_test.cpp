#include "humoto_io.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::data::humoto_detail;
int main() {
  try {
    nlohmann::json j = {
        {"z", "comma, colon: quote\""}, {"a", {1, 2}}, {"unicode", "\xc3\xa9"}};
    const std::string expected = "{\"a\": [1, 2], \"unicode\": \"\\u00e9\", "
                                 "\"z\": \"comma, colon: quote\\\"\"}";
    if (metadata_json(j) != expected)
      throw std::runtime_error("Python metadata serialization");
    auto a = umr::unicode_strings({"held", "far", "\xc3\xa9"});
    if (strings(a) != std::vector<std::string>{"held", "far", "\xc3\xa9"})
      throw std::runtime_error("object name decoding");
    for (const char *next : {"--fps", "-h"}) {
      char cmd[] = "humoto-to-smplx", flag[] = "--root";
      char *argv[] = {cmd, flag, const_cast<char *>(next)};
      int i = 1;
      bool rejected = false;
      try {
        (void)argument(i, 3, argv, "--root");
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      if (!rejected || i != 1)
        throw std::runtime_error("missing value consumes flag");
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
