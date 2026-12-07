#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

namespace htmr::emr::vis::detail {

struct Glyph {
  int x;
  int y;
  int width;
  int height;
  int advance;
  std::size_t offset;
};

struct FontData {
  std::vector<unsigned char> bytes;
  std::vector<std::map<std::uint32_t, Glyph>> sizes;
  FontData();
};

const FontData& font_data();
const Glyph& glyph(std::uint32_t code, int size);

}  // namespace htmr::emr::vis::detail
