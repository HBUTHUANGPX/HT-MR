#include "common.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <unistd.h>
using namespace htmr::emr::setup;
int main(int argc, char **argv) {
  try {
    auto check = [](bool ok, const char *why) {
      if (!ok)
        throw std::runtime_error(why);
    };
    struct Case {
      double x;
      int digits;
      double expected;
    };
    const Case cases[] = {{.83565, 4, .8357},
                          {-.83565, 4, -.8357},
                          {2.675, 2, 2.67},
                          {1.005, 2, 1.0},
                          {.125, 2, .12},
                          {.375, 2, .38},
                          {149.99, -2, 100},
                          {150, -2, 200},
                          {250, -2, 200},
                          {-250, -2, -200},
                          {1e308, 4, 1e308},
                          {1e-310, 310, 1e-310},
                          {1., std::numeric_limits<int>::min(), 0},
                          {1., std::numeric_limits<int>::max(), 1}};
    for (const auto &c : cases) {
      double got = rounded(c.x, c.digits);
      if (got != c.expected) {
        std::cerr << std::setprecision(17) << c.x << " digits=" << c.digits
                  << " got=" << got << " expected=" << c.expected << '\n';
        return 1;
      }
    }
    check(std::signbit(rounded(-.00001, 2)), "negative rounded zero sign");
    check(std::signbit(rounded(-0., 4)), "negative zero sign");
    check(std::isinf(rounded(std::numeric_limits<double>::infinity(), 4)),
          "infinity preserved");
    check(std::isnan(rounded(std::numeric_limits<double>::quiet_NaN(), 4)),
          "NaN preserved");
    bool overflow = false;
    try {
      rounded(std::numeric_limits<double>::max(), -308);
    } catch (const std::overflow_error &) {
      overflow = true;
    }
    check(overflow, "decimal rounding overflow rejected");
    Path file = argc > 1 ? Path(argv[1])
                         : Path("/tmp") / ("htmr-rounding-" +
                                           std::to_string(getpid()) + ".yml");
    Json original = {{"small", 1e-7},
                     {"large", 1e20},
                     {"negative", -1e-8},
                     {"subnormal", std::numeric_limits<double>::denorm_min()},
                     {"text", "1e-7"},
                     {"nested", Json::array({1e-9, "-1e+20", 42})}};
    write_yaml(file, original, "test_rounding");
    // Native YAML accepts more scalar spellings than PyYAML 1.1. Assert the
    // decimal mantissas as well, so removing the writer fix fails this test.
    std::ifstream input(file);
    std::string emitted((std::istreambuf_iterator<char>(input)), {});
    for (auto spelling :
         {"1.0e-07", "1.0e+20", "-1.0e-08", "5.0e-324", "1.0e-09"})
      check(emitted.find(spelling) != std::string::npos,
            "YAML 1.1 exponent needs decimal mantissa");
    Json decoded = read_yaml(file);
    for (auto key : {"small", "large", "negative", "subnormal"})
      check(decoded.at(key).is_number() &&
                decoded.at(key).get<double>() == original.at(key).get<double>(),
            "YAML exponent numeric roundtrip");
    check(decoded.at("text").is_string() &&
              decoded.at("text") == original.at("text"),
          "numeric-looking string preserved");
    check(decoded.at("nested") == original.at("nested"),
          "nested numeric/string values preserved");
    if (argc == 1)
      std::filesystem::remove(file);
    std::cout << "14 rounding cases, special values, overflow and YAML "
                 "exponent roundtrips passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
