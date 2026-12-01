#include "umr/unicode.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <cstring>
namespace umr {
Array unicode_scalar(const std::string &s) {
  std::vector<uint32_t> points;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i++];
    uint32_t value = c;
    int extra = 0;
    if (c >= 240) {
      value = c & 7;
      extra = 3;
    } else if (c >= 224) {
      value = c & 15;
      extra = 2;
    } else if (c >= 192) {
      value = c & 31;
      extra = 1;
    }
    for (int j = 0; j < extra; ++j) {
      if (i == s.size())
        throw Error("ValueError", "truncated UTF8");
      value = (value << 6) | (static_cast<unsigned char>(s[i++]) & 63);
    }
    points.push_back(value);
  }
  size_t width = std::max<size_t>(1, points.size());
  points.resize(width, 0);
  std::vector<std::byte> bytes(width * 4);
  std::memcpy(bytes.data(), points.data(), bytes.size());
  return make_array("<U" + std::to_string(width), {}, false, std::move(bytes));
}
std::string unicode_scalar_text(const Array &a) {
  if (a.nbytes != a.itemsize)
    throw Error("ValueError", "expected scalar string");
  if (a.dtype[1] == 'S') {
    std::string s(reinterpret_cast<const char *>(a.data), a.itemsize);
    while (!s.empty() && !s.back())
      s.pop_back();
    return s;
  }
  if (a.dtype[1] != 'U')
    throw Error("ValueError", "expected unicode scalar");
  std::string s;
  auto *p = reinterpret_cast<const uint32_t *>(a.data);
  for (size_t i = 0; i < a.itemsize / 4; ++i) {
    uint32_t c = p[i];
    if (!c)
      continue;
    if (c < 128)
      s += char(c);
    else if (c < 2048) {
      s += char(192 | (c >> 6));
      s += char(128 | (c & 63));
    } else if (c < 65536) {
      s += char(224 | (c >> 12));
      s += char(128 | ((c >> 6) & 63));
      s += char(128 | (c & 63));
    } else {
      s += char(240 | (c >> 18));
      s += char(128 | ((c >> 12) & 63));
      s += char(128 | ((c >> 6) & 63));
      s += char(128 | (c & 63));
    }
  }
  return s;
}
Array unicode_strings(const std::vector<std::string> &strings) {
  std::vector<Array> encoded;
  size_t width = 4;
  for (auto &s : strings) {
    encoded.push_back(unicode_scalar(s));
    width = std::max(width, encoded.back().nbytes);
  }
  std::vector<std::byte> bytes(width * strings.size(), std::byte(0));
  for (size_t i = 0; i < encoded.size(); ++i)
    std::memcpy(bytes.data() + i * width, encoded[i].data, encoded[i].nbytes);
  return make_array("<U" + std::to_string(width / 4), {strings.size()}, false,
                    std::move(bytes));
}
} // namespace umr
