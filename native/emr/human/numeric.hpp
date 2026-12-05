#pragma once
#include "umr/array.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace htmr::emr::detail {
template<class T> T numeric_bytes(const std::byte* source, bool swap) {
  std::array<std::byte, sizeof(T)> bytes;
  std::memcpy(bytes.data(), source, sizeof(T));
  if (swap) std::reverse(bytes.begin(), bytes.end());
  T value;
  std::memcpy(&value, bytes.data(), sizeof(T));
  return value;
}

// NumPy real numeric arrays are converted to float64 before SOMA FK.
// The caller materializes C-contiguous arrays before indexing here.
inline double numeric_value(const umr::Array& a, size_t index = 0) {
  if (a.dtype.size() < 3 || !a.itemsize || index >= a.nbytes / a.itemsize)
    throw std::invalid_argument("invalid SOMA numeric array");
  const auto* p = a.data + index * a.itemsize;
  const char order = a.dtype[0], kind = a.dtype[1];
  const bool swap = (order == '>' && std::endian::native == std::endian::little) ||
                    (order == '<' && std::endian::native == std::endian::big);
  if (kind == 'f') {
    if (a.itemsize == 8) return numeric_bytes<double>(p, swap);
    if (a.itemsize == 4) return numeric_bytes<float>(p, swap);
    if (a.itemsize == 2) {
      const auto bits = numeric_bytes<uint16_t>(p, swap);
      const int exponent = (bits >> 10) & 31, fraction = bits & 1023;
      double magnitude;
      if (exponent == 31)
        magnitude = fraction ? std::numeric_limits<double>::quiet_NaN()
                             : std::numeric_limits<double>::infinity();
      else if (!exponent) magnitude = std::ldexp(double(fraction), -24);
      else magnitude = std::ldexp(double(1024 + fraction), exponent - 25);
      return std::copysign(magnitude, bits & 0x8000 ? -1. : 1.);
    }
  }
  if (kind == 'i') {
    switch (a.itemsize) {
      case 1: return numeric_bytes<int8_t>(p, false);
      case 2: return numeric_bytes<int16_t>(p, swap);
      case 4: return numeric_bytes<int32_t>(p, swap);
      case 8: return static_cast<double>(numeric_bytes<int64_t>(p, swap));
    }
  }
  if (kind == 'u') {
    switch (a.itemsize) {
      case 1: return numeric_bytes<uint8_t>(p, false);
      case 2: return numeric_bytes<uint16_t>(p, swap);
      case 4: return numeric_bytes<uint32_t>(p, swap);
      case 8: return static_cast<double>(numeric_bytes<uint64_t>(p, swap));
    }
  }
  if (kind == 'b' && a.itemsize == 1) return numeric_bytes<uint8_t>(p, false) != 0;
  throw std::invalid_argument("unsupported SOMA numeric dtype: " + a.dtype);
}
} // namespace htmr::emr::detail
