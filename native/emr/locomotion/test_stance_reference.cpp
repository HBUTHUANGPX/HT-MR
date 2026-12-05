#include "contacts.hpp"
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

template<class T> T read(std::istream& f) {
  T value; f.read(reinterpret_cast<char*>(&value), sizeof(value));
  if (!f) throw std::runtime_error("truncated stance fixture");
  return value;
}
int main(int argc, char** argv) { try {
  if (argc != 2) return 2;
  std::ifstream f(argv[1], std::ios::binary);
  if (read<uint32_t>(f) != 0x434e5453) throw std::runtime_error("stance fixture magic");
  const auto cases = read<uint32_t>(f);
  std::size_t values = 0, different = 0;
  double maximum = 0.;
  for (uint32_t c = 0; c < cases; ++c) {
    const auto frames = read<uint32_t>(f), minimum = read<uint32_t>(f);
    const auto ramp = read<uint32_t>(f), settle = read<uint32_t>(f);
    Eigen::MatrixXd xy(frames, 2);
    for (uint32_t t = 0; t < frames; ++t)
      for (int k = 0; k < 2; ++k) xy(t, k) = read<double>(f);
    std::vector<bool> contact(frames);
    for (uint32_t t = 0; t < frames; ++t) contact[t] = read<uint8_t>(f);
    const auto actual = htmr::emr::stance_targets(xy, contact, minimum, ramp, settle);
    for (uint32_t t = 0; t < frames; ++t) for (int k = 0; k < 2; ++k) {
      const double expected = read<double>(f), value = actual(t, k); ++values;
      if (std::memcmp(&value, &expected, 8)) {
        if (different++ < 10) std::cerr << "case=" << c << " frame=" << t << " axis=" << k
            << " got=" << std::hexfloat << value << " expected=" << expected << '\n';
        maximum = std::max(maximum, std::abs(value - expected));
      }
    }
  }
  if (f.peek() != EOF) throw std::runtime_error("extra stance fixture data");
  std::cout << cases << " cases, " << values << " values, " << different << " different, max_abs=" << maximum << '\n';
  return different ? 1 : 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
