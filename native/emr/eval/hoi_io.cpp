#include "hoi_io.hpp"
#include "hoi_reports.hpp"
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
namespace htmr::emr::eval::hoi_eval {
namespace {
const umr::Array *find(const umr::Cache &c, const std::string &name) {
  for (auto &[k, a] : c)
    if (k == name)
      return &a;
  return nullptr;
}
const umr::Array &field(const umr::Cache &c, const std::string &name) {
  auto a = find(c, name);
  if (!a)
    throw std::invalid_argument("missing HOI result array " + name);
  return *a;
}
double number(const umr::Array &a, size_t index) {
  if (a.itemsize > 8 || a.itemsize == 0 || index >= a.nbytes / a.itemsize)
    throw std::invalid_argument("invalid HOI array scalar");
  std::array<std::byte, 8> bytes{};
  std::memcpy(bytes.data(), a.data + index * a.itemsize, a.itemsize);
  bool big = a.dtype[0] == '>';
  if (a.itemsize > 1 && big == (std::endian::native == std::endian::little))
    std::reverse(bytes.begin(), bytes.begin() + a.itemsize);
  auto cast = [&]<class T>() {
    T x;
    std::memcpy(&x, bytes.data(), sizeof(T));
    return double(x);
  };
  char kind = a.dtype.at(1);
  if (kind == 'f') {
    if (a.itemsize == 2) {
      uint16_t bits;
      std::memcpy(&bits, bytes.data(), sizeof(bits));
      const unsigned exponent = (bits >> 10) & 31, mantissa = bits & 1023;
      double value =
          exponent == 31 ? (mantissa ? std::numeric_limits<double>::quiet_NaN()
                                     : std::numeric_limits<double>::infinity())
          : exponent == 0
              ? std::ldexp(double(mantissa), -24)
              : std::ldexp(double(1024 + mantissa), int(exponent) - 25);
      return bits & 0x8000 ? -value : value;
    }

    if (a.itemsize == 8)
      return cast.operator()<double>();
    if (a.itemsize == 4)
      return cast.operator()<float>();
  }
  if (kind == 'i') {
    if (a.itemsize == 8)
      return cast.operator()<int64_t>();
    if (a.itemsize == 4)
      return cast.operator()<int32_t>();
    if (a.itemsize == 2)
      return cast.operator()<int16_t>();
    if (a.itemsize == 1)
      return cast.operator()<int8_t>();
  }
  if (kind == 'u' || kind == 'b') {
    if (a.itemsize == 8)
      return cast.operator()<uint64_t>();
    if (a.itemsize == 4)
      return cast.operator()<uint32_t>();
    if (a.itemsize == 2)
      return cast.operator()<uint16_t>();
    if (a.itemsize == 1)
      return cast.operator()<uint8_t>();
  }
  throw std::invalid_argument("unsupported HOI array dtype " + a.dtype);
}
double at(const umr::Array &a, std::initializer_list<size_t> indices) {
  if (indices.size() != a.shape.size())
    throw std::invalid_argument("HOI array rank mismatch");
  size_t off = 0, stride = 1, k = 0;
  for (auto i : indices) {
    if (i >= a.shape[k])
      throw std::out_of_range("HOI array index");
    if (a.fortran) {
      off += i * stride;
      stride *= a.shape[k];
    } else
      off = off * a.shape[k] + i;
    ++k;
  }
  return number(a, off);
}
std::vector<hoi::Pose> poses(const umr::Array &a, size_t frames) {
  if (a.shape != std::vector<size_t>{frames, 4, 4})
    throw std::invalid_argument("invalid HOI pose dimensions");
  std::vector<hoi::Pose> ps(frames);
  for (size_t t = 0; t < frames; ++t)
    for (size_t i = 0; i < 4; ++i)
      for (size_t j = 0; j < 4; ++j)
        ps[t](i, j) = at(a, {t, i, j});
  return ps;
}
} // namespace
Eigen::MatrixXd result_matrix(const umr::Array &a) {
  if (a.shape.size() != 2)
    throw std::invalid_argument("HOI trajectory must have rank 2");
  Eigen::MatrixXd q(a.shape[0], a.shape[1]);
  for (size_t i = 0; i < a.shape[0]; ++i)
    for (size_t j = 0; j < a.shape[1]; ++j)
      q(i, j) = at(a, {i, j});
  return q;
}
hoi::HoiResult load_hoi_result(std::filesystem::path path) {
  auto js = path;
  js.replace_extension(".json");
  auto info = read_json(js);
  if (info.value("format", std::string{}) != "emr_hoi_result_v1")
    throw std::invalid_argument(js.filename().string() +
                                ": not an emr_hoi_result_v1 result");
  path.replace_extension(".npz");
  auto cache = umr::load_cache(path);
  hoi::HoiResult r;
  r.robot = info.at("robot");
  r.method = info.at("method");
  r.clip = info.at("clip");
  r.fps = info.at("fps");
  r.joint_names = info.at("joint_names").get<std::vector<std::string>>();
  r.q = result_matrix(field(cache, "q"));
  size_t T = r.q.rows();
  if (r.q.cols() != Eigen::Index(7 + r.joint_names.size()))
    throw std::invalid_argument("HOI q/joint_names mismatch");
  r.object_poses = poses(field(cache, "object_poses"), T);
  r.object_scale = info.value("object_scale", 1.);
  r.table_scale = info.value("table_scale", 1.);
  if (auto a = find(cache, "table_poses"))
    r.table_poses = poses(*a, T);
  r.frames.resize(T);
  std::iota(r.frames.begin(), r.frames.end(), 0);
  if (auto a = find(cache, "frames")) {
    if (a->shape != std::vector<size_t>{T})
      throw std::invalid_argument("HOI frames shape mismatch");
    for (size_t t = 0; t < T; ++t)
      r.frames[t] = int64_t(number(*a, t));
  }
  for (auto key : {"timing", "diagnostics", "meta"}) {
    auto v = to_value(info.value(key, Json::object()));
    if (std::string(key) == "timing")
      r.timing = v;
    else if (std::string(key) == "diagnostics")
      r.diagnostics = v;
    else
      r.meta = v;
  }
  if (info.contains("part_names") && !info["part_names"].is_null())
    r.part_names = info["part_names"].get<std::vector<std::string>>();
  if (auto a = find(cache, "part_poses")) {
    if (a->shape != std::vector<size_t>{T, r.part_names.size(), 4, 4})
      throw std::invalid_argument("HOI part_poses/part_names mismatch");
    r.part_poses.resize(r.part_names.size(), std::vector<hoi::Pose>(T));
    for (size_t t = 0; t < T; ++t)
      for (size_t p = 0; p < r.part_names.size(); ++p)
        for (size_t i = 0; i < 4; ++i)
          for (size_t j = 0; j < 4; ++j)
            r.part_poses[p][t](i, j) = at(*a, {t, p, i, j});
  } else {
    r.part_poses = {r.object_poses};
    r.part_names = {r.part_names.empty() ? "object" : r.part_names.front()};
  }
  for (auto &[k, a] : cache)
    if (k.starts_with("extra_"))
      r.extra.emplace_back(k.substr(6), std::move(a));
  return r;
}
} // namespace htmr::emr::eval::hoi_eval
