#pragma once
#include "common/platform.hpp"
#include "emr/config/registry.hpp"
#include "roots.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "umr/array.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <nlohmann/json.hpp>
namespace htmr::emr::data::humoto_detail {
using Json = nlohmann::ordered_json;
inline EmrRoots roots() {
  auto exe = htmr::common::executable_path();
  auto registered = emr_roots(environment_root("HTMR_EMR_ROOT",
                                    cli_repository_root(exe,
#ifdef HTMR_EMR_SOURCE_ROOT
                                                        HTMR_EMR_SOURCE_ROOT
#else
                                                        std::filesystem::current_path()
#endif
                                                        ),
                                    std::filesystem::current_path()));
  registered.config = htmr::emr::data::roots().config;
  return registered;
}
inline std::filesystem::path env(const char *k, std::filesystem::path fallback) {
  const char *v = std::getenv(k);
  return v && *v ? std::filesystem::path(v) : fallback;
}
// Match json.dumps(sort_keys=True), including separators and ASCII escaping.
inline std::string metadata_json(const nlohmann::json &j) {
  auto s = j.dump(-1, ' ', true);
  std::string out;
  bool quote = false, escape = false;
  for (char c : s) {
    out += c;
    if (quote) {
      if (escape)
        escape = false;
      else if (c == '\\')
        escape = true;
      else if (c == '"')
        quote = false;
    } else if (c == '"')
      quote = true;
    else if (c == ':' || c == ',')
      out += ' ';
  }
  return out;
}
inline Json read_json(const std::filesystem::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::runtime_error("cannot read " + p.string());
  Json j;
  f >> j;
  return j;
}
inline void write_json(const std::filesystem::path &p, const Json &j) {
  std::ofstream f(p);
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
  f << j.dump(1);
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
}
inline std::string argument(int &i, int n, char **v, const std::string &key) {
  if (i + 1 >= n || std::string(v[i + 1]).starts_with("--") ||
      std::string(v[i + 1]) == "-h")
    throw std::invalid_argument("missing value for " + key);
  return v[++i];
}
inline const umr::Array &field(const umr::Cache &c, const std::string &key) {
  for (auto &[k, a] : c)
    if (k == key)
      return a;
  throw std::runtime_error("missing NPZ field " + key);
}
inline std::vector<std::string> strings(const umr::Array &a) {
  if (a.dtype.find('U') == std::string::npos)
    throw std::runtime_error("expected unicode array");
  size_t n = 1;
  for (auto d : a.shape)
    n *= d;
  std::vector<std::string> out;
  for (size_t i = 0; i < n; ++i) {
    auto b = a;
    b.shape = {};
    b.nbytes = b.itemsize;
    b.data = a.data + i * a.itemsize;
    out.push_back(umr::unicode_scalar_text(b));
  }
  return out;
}
} // namespace htmr::emr::data::humoto_detail
