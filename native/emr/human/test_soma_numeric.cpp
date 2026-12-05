#include "soma.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace {
umr::Array numbers(const std::string& dtype, std::vector<size_t> shape,
                   const std::vector<int>& values) {
  const size_t width = std::stoul(dtype.substr(2));
  std::vector<std::byte> bytes(values.size() * width);
  for (size_t i = 0; i < values.size(); ++i) {
    uint64_t bits = static_cast<uint64_t>(values[i]);
    if (dtype[1] == 'f') {
      if (width == 8) bits = std::bit_cast<uint64_t>(double(values[i]));
      else if (width == 4) bits = std::bit_cast<uint32_t>(float(values[i]));
      else if (width == 2) {
        // Values in this fixture are 0, 1 and 30; independent IEEE binary16 encodings.
        bits = values[i] == 0 ? 0 : values[i] == 1 ? 0x3c00 : 0x4f80;
      }
    }
    for (size_t b = 0; b < width; ++b) {
      const size_t shift = dtype[0] == '>' ? width - b - 1 : b;
      bytes[i * width + b] = std::byte((bits >> (8 * shift)) & 255);
    }
  }
  return umr::make_array(dtype, std::move(shape), false, std::move(bytes));
}
}

int main(int argc, char** argv) {
  try {
    if (argc != 2) return 2;
    const auto path = std::filesystem::path(argv[1]);
    std::filesystem::create_directories(path.parent_path());
    const std::vector<std::string> types{
      "<f8", ">f8", "<f4", ">f4", "<f2", ">f2",
      "|i1", "<i2", ">i2", "<i4", ">i4", "<i8", ">i8",
      "|u1", "<u2", ">u2", "<u4", ">u4", "<u8", ">u8"};
    for (const auto& dtype : types) {
      umr::Cache arrays{
        {"joint_names", umr::unicode_strings(htmr::emr::soma_joint_names())},
        {"poses", numbers(dtype, {2,77,3}, std::vector<int>(2*77*3))},
        {"transl", numbers(dtype, {2,3}, {0,0,0,1,1,1})},
        {"rest_joints", numbers(dtype, {77,3}, std::vector<int>(77*3))},
        {"rest_ground_y", numbers(dtype, {}, {0})},
        {"fps", numbers(dtype, {}, {30})},
        {"up", umr::unicode_scalar("z")}};
      umr::save_result_npz(path, arrays, false);
      htmr::emr::HumanMotion motion;
      try { motion = htmr::emr::load_prepared_soma_npz(path); }
      catch (const std::exception& e) { throw std::runtime_error(dtype + ": " + e.what()); }
      if (motion.num_frames()!=2 || motion.fps!=30.) throw std::runtime_error(dtype+": frame metadata");
      for (size_t j=0;j<77;++j) {
        if (motion.positions[j]!=Eigen::Vector3d::Zero() ||
            motion.positions[77+j]!=Eigen::Vector3d::Ones() ||
            motion.rotations[77+j]!=Eigen::Matrix3d::Identity())
          throw std::runtime_error(dtype+": imported motion changed");
      }
    }
    std::filesystem::remove(path);
    std::cout << "20 numeric dtype/endian motion imports passed\n";
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
