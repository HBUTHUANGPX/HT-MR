#include "bench_output.hpp"
#include "hand_float_fk.hpp"
#include "emr/human/numeric.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace htmr::emr {
namespace {
using V = umr::Value;
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
void need(bool ok, const std::string& why) {
  if (!ok) throw std::invalid_argument("hand bench output: " + why);
}
V integer(std::size_t n) { return V::integer(std::to_string(n)); }
const V& member(const V& v, const std::string& k) {
  const auto* p = v.find(k);
  need(v.kind == V::Kind::Object && p, "missing JSON member " + k);
  return *p;
}
double number(const V& v) {
  if (v.kind == V::Kind::Float) return v.real;
  if (v.kind == V::Kind::Integer) return std::stod(v.text);
  throw std::invalid_argument("hand bench output: expected number");
}
std::size_t index(const V& v) {
  need(v.kind == V::Kind::Integer && !v.text.empty() && v.text[0] != '-', "expected nonnegative integer");
  std::size_t used = 0;
  auto x = std::stoull(v.text, &used);
  need(used == v.text.size() && x <= std::numeric_limits<std::size_t>::max(), "integer range");
  return static_cast<std::size_t>(x);
}
std::string text(const V& v) { need(v.kind == V::Kind::String, "expected string"); return v.text; }
V strings(const std::vector<std::string>& names) {
  V a = V::array(); for (const auto& s : names) a.items.push_back(V::string(s)); return a;
}
V jsonable(V v) {
  if (v.kind == V::Kind::Float && !std::isfinite(v.real)) return {};
  for (auto& x : v.items) x = jsonable(std::move(x));
  for (auto& p : v.entries) p.second = jsonable(std::move(p.second));
  return v;
}
V without(const V& v, const std::set<std::string>& keys) {
  need(v.kind == V::Kind::Object, "expected object");
  V out = V::object();
  for (const auto& p : v.entries) if (!keys.count(p.first)) out.set(p.first, p.second);
  return out;
}
void merge(V& dst, const V& src) {
  need(src.kind == V::Kind::Object && dst.kind == V::Kind::Object, "info must be an object");
  for (const auto& [k, v] : src.entries) {
    auto* old = dst.find(k);
    if (old && old->kind == V::Kind::Object && v.kind == V::Kind::Object) merge(*old, v);
    else dst.set(k, v);
  }
}
// json.dumps defaults to ensure_ascii=True and separators (', ', ': ').
// Scalar string widths in NPY depend on those exact characters.
std::string ascii_quote(const std::string& s) {
  std::string quoted = V::string(s).json(), out;
  static constexpr char hex[] = "0123456789abcdef";
  auto escape = [&](std::uint32_t c) {
    out += "\\u";
    for (int shift : {12, 8, 4, 0}) out += hex[(c >> shift) & 15];
  };
  for (std::size_t i = 0; i < quoted.size();) {
    auto c = static_cast<unsigned char>(quoted[i++]);
    if (c < 127) { out += static_cast<char>(c); continue; }
    if (c == 127) { escape(c); continue; }
    int extra = c >= 240 ? 3 : c >= 224 ? 2 : 1;
    std::uint32_t cp = c & (extra == 3 ? 7 : extra == 2 ? 15 : 31);
    for (int j = 0; j < extra; ++j) {
      need(i < quoted.size() && (static_cast<unsigned char>(quoted[i]) & 192) == 128, "invalid UTF-8 JSON string");
      cp = (cp << 6) | (static_cast<unsigned char>(quoted[i++]) & 63);
    }
    need(cp <= 0x10ffff, "invalid Unicode code point");
    if (cp < 65536) escape(cp);
    else { cp -= 65536; escape(0xd800 + (cp >> 10)); escape(0xdc00 + (cp & 1023)); }
  }
  return out;
}
std::string float_repr(double x) {
  if (!std::isfinite(x)) return V::floating(x).json();
  char buffer[64];
  const auto r = std::to_chars(buffer, buffer + sizeof(buffer), x, std::chars_format::general);
  need(r.ec == std::errc(), "cannot format float");
  std::string s(buffer, r.ptr);
  const auto e = s.find('e');
  if (e != std::string::npos) {
    const int exponent = std::stoi(s.substr(e + 1));
    if (exponent >= -4 && exponent < 16) {
      const bool negative = s.front() == '-';
      std::string digits = s.substr(negative ? 1 : 0, e - (negative ? 1 : 0));
      digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
      const int point = exponent + 1;
      if (point <= 0) s = "0." + std::string(-point, '0') + digits;
      else if (point >= static_cast<int>(digits.size())) s = digits + std::string(point - digits.size(), '0') + ".0";
      else s = digits.substr(0, point) + "." + digits.substr(point);
      if (negative) s.insert(s.begin(), '-');
    }
  }
  if (s.find_first_of(".e") == std::string::npos) s += ".0";
  return s;
}
std::string dumps(const V& v, bool pretty = false, int level = 0) {
  if (v.kind == V::Kind::String) return ascii_quote(v.text);
  if (v.kind == V::Kind::Float) return float_repr(v.real);
  if (v.kind != V::Kind::Array && v.kind != V::Kind::Object) return v.json();
  const bool object = v.kind == V::Kind::Object;
  const std::size_t n = object ? v.entries.size() : v.items.size();
  std::string s = object ? "{" : "[";
  for (std::size_t i = 0; i < n; ++i) {
    if (i) s += pretty ? "," : ", ";
    if (pretty) s += "\n" + std::string(level + 1, ' ');
    if (object) s += ascii_quote(v.entries[i].first) + ": ";
    s += dumps(object ? v.entries[i].second : v.items[i], pretty, level + 1);
  }
  if (pretty && n) s += "\n" + std::string(level, ' ');
  return s + (object ? "}" : "]");
}
void write_text(const std::filesystem::path& path, const std::string& content) {
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f || !(f << content)) throw std::runtime_error("cannot write hand bench output " + path.string());
  f.close();
  if (!f) throw std::runtime_error("cannot finish hand bench output " + path.string());
}
V read_json(const std::filesystem::path& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read hand bench output " + path.string());
  std::string contents(std::istreambuf_iterator<char>(f), {});
  if (f.bad()) throw std::runtime_error("cannot finish reading " + path.string());
  return umr::parse_json(contents);
}
template<class T> umr::Array numeric_array(const char* dtype, std::vector<std::size_t> shape,
                                         const std::vector<T>& data) {
  std::vector<std::byte> bytes(data.size() * sizeof(T));
  if (!bytes.empty()) std::memcpy(bytes.data(), data.data(), bytes.size());
  if constexpr (sizeof(T) > 1) {
    if (std::endian::native == std::endian::big)
      for (std::size_t i = 0; i < bytes.size(); i += sizeof(T))
        std::reverse(bytes.begin() + i, bytes.begin() + i + sizeof(T));
  }
  return umr::make_array(dtype, std::move(shape), false, std::move(bytes));
}
umr::Array doubles(std::vector<std::size_t> shape, const std::vector<double>& values) {
  return numeric_array("<f8", std::move(shape), values);
}
umr::Array bools(const std::vector<bool>& values) {
  std::vector<std::uint8_t> bytes; bytes.reserve(values.size());
  for (bool b : values) bytes.push_back(b);
  return numeric_array("|b1", {values.size()}, bytes);
}
umr::Array matrix(const Eigen::MatrixXd& m) {
  std::vector<double> values; values.reserve(m.size());
  for (Eigen::Index i = 0; i < m.rows(); ++i)
    for (Eigen::Index j = 0; j < m.cols(); ++j) values.push_back(m(i, j));
  return doubles({static_cast<std::size_t>(m.rows()), static_cast<std::size_t>(m.cols())}, values);
}
const umr::Array* find_array(const umr::Cache& cache, const std::string& key) {
  const umr::Array* found = nullptr;
  for (const auto& p : cache) if (p.first == key) { need(!found, "duplicate array " + key); found = &p.second; }
  return found;
}
const umr::Array& array(const umr::Cache& cache, const std::string& key) {
  const auto* p = find_array(cache, key); need(p, "missing array " + key); return *p;
}
std::vector<double> numbers(const umr::Array& source, std::size_t length) {
  need(source.shape == std::vector<std::size_t>{length}, "metric column dimensions");
  auto a = umr::contiguous_array(source);
  std::vector<double> out(length);
  for (std::size_t i = 0; i < length; ++i) out[i] = detail::numeric_value(a, i);
  return out;
}
Eigen::MatrixXd load_matrix(const umr::Array& source) {
  need(source.shape.size() == 2 && source.shape[1] >= 6, "invalid trajectory dimensions");
  const auto a = umr::contiguous_array(source);
  Eigen::MatrixXd out(a.shape[0], a.shape[1]);
  for (std::size_t i = 0; i < a.shape[0]; ++i)
    for (std::size_t j = 0; j < a.shape[1]; ++j) out(i,j) = detail::numeric_value(a, i * a.shape[1] + j);
  need(out.allFinite(), "nonfinite trajectory");
  return out;
}
void validate_metrics(const HandClipMetrics& m) {
  need(m.frame_has_anchor.size() == m.num_frames, "metric frame mask dimensions");
  for (const auto* v : {&m.penetration_mm, &m.penetration_shell_mm, &m.penetration_cavity_mm})
    need(!*v || (*v)->size() == m.num_frames, "metric penetration dimensions");
  need(m.options.delta_c >= 0 && std::isfinite(m.options.delta_c) && std::isfinite(m.options.cone_deg), "metric thresholds");
  for (const auto& r : m.records) need(r.frame < m.num_frames, "metric frame index");
}
void validate_methods(const std::vector<HandBenchMethod>& methods) {
  need(!methods.empty(), "no methods");
  std::set<std::string> names, keys;
  for (const auto& m : methods) {
    need(!m.name.empty() && m.name.find_first_of("/\\") == std::string::npos && names.insert(m.name).second,
         "invalid/duplicate method name");
    for (const auto& suffix : {"", "_raw", "_init", "_left_robot"})
      need(keys.insert("q_" + m.name + suffix).second, "colliding trajectory keys");
  }
}
double median(std::vector<double> x) {
  if (x.empty()) return nan;
  for (double v : x) if (std::isnan(v)) return nan;
  std::sort(x.begin(), x.end());
  const auto n = x.size();
  return n % 2 ? x[n / 2] : (x[n / 2 - 1] + x[n / 2]) / 2;
}
double mean(const std::vector<int>& x) {
  double sum = 0; for (int v : x) sum += v; return x.empty() ? nan : sum / x.size();
}
std::string side(const V& r) {
  const auto* p = r.find("side"); return p ? text(*p) : "right";
}
std::string label(const HandBenchSummaryOptions& o, const std::string& method) {
  if (auto it = o.labels.find(method); it != o.labels.end()) return it->second;
  static const std::map<std::string, std::string> labels{
    {"contact_frax", "CARD + frax"},
    {"contact_surface", "Anchors on a keypoint prior + surface polish"},
    {"contact_surface_strict", "Anchors on a keypoint prior + strict surface polish"},
    {"interaction_mesh", "Interaction mesh (keypoints + object mesh)"}};
  auto it = labels.find(method); return it == labels.end() ? method : it->second;
}
struct TableRow { const char* label; const char* key; const char* kind; };
constexpr TableRow rows_schema[] = {
  {"Contact rate (%) ↑", "contact_rate", "rate"},
  {"Correct region (%) ↑", "correct_region_rate", "rate"},
  {"In-cone (%) ↑", "in_cone_rate", "rate"},
  {"Gap (mm) ↓", "gap_mm_tab1", "mm"},
  {"Penetration (mm) ↓", "pen_mm_tab1", "mm"},
  {"Correct pad (%) ↑", "correct_pad_rate", "rate"},
  {"Anchor-frames", "n_anchor_frames", "count"}, {"Clips", "n_clips", "count"}};
std::string fmt(const V* v, const std::string& kind) {
  if (!v || v->kind == V::Kind::Null) return "–";
  const double x = number(*v);
  if (!std::isfinite(x)) return "–";
  if (kind == "count" && v->kind == V::Kind::Integer) return v->text;
  std::ostringstream s; s.imbue(std::locale::classic());
  s << std::fixed << std::setprecision(kind == "mm" ? 2 : kind == "count" ? 0 : 1)
    << (kind == "rate" ? x * 100 : x);
  return s.str();
}
std::string fmt(double x, const std::string& kind) { const auto v = V::floating(x); return fmt(&v, kind); }
std::string join(const std::vector<std::string>& values, const std::string& sep) {
  std::string out;
  for (const auto& s : values) { if (!out.empty()) out += sep; out += s; }
  return out;
}
void append_table(std::vector<std::string>& md, const std::vector<std::string>& labels,
                  const std::vector<V>& results) {
  md.push_back("| Metric | " + join(labels, " | ") + " |");
  std::string divider = "|---|"; for (std::size_t i = 0; i < labels.size(); ++i) divider += "---:|";
  md.push_back(divider);
  for (const auto& r : rows_schema) {
    std::vector<std::string> cells;
    for (const auto& result : results) cells.push_back(fmt(result.find(r.key), r.kind));
    md.push_back(std::string("| ") + r.label + " | " + join(cells, " | ") + " |");
  }
}
std::set<std::string> metric_fields(const std::string& p) {
  std::set<std::string> out;
  for (const char* k : {"frame", "pad", "force", "inside", "gap_mm", "within_delta", "nearest_sample",
      "nearest_sample_dist_mm", "nearest_sample_palmar", "established", "established_sentence",
      "established_grouped", "cos_normal", "in_cone", "nearest_palmar_pad", "nearest_palmar_dist_mm",
      "correct_region", "correct_pad", "lists"}) out.insert(p + "records_" + k);
  for (const char* k : {"frame_has_anchor", "penetration_mm", "penetration_shell_mm", "penetration_cavity_mm", "info"})
    out.insert(p + k);
  return out;
}
} // namespace

umr::Cache hand_metrics_npz(const HandClipMetrics& m, const std::string& prefix, const V& meta) {
  validate_metrics(m);
  const std::size_t n = m.records.size();
  const std::string p = prefix + "records_";
  umr::Cache arrays;
  auto ints = [&](const char* key, auto get) {
    std::vector<std::int64_t> data; data.reserve(n);
    for (const auto& r : m.records) { const auto x = get(r); need(x <= std::size_t(INT64_MAX), "metric integer overflow"); data.push_back(x); }
    arrays.emplace_back(p + key, numeric_array("<i8", {n}, data));
  };
  auto floats = [&](const char* key, auto get) {
    std::vector<double> data; data.reserve(n);
    for (const auto& r : m.records) data.push_back(get(r));
    arrays.emplace_back(p + key, doubles({n}, data));
  };
  auto flags = [&](const char* key, auto get) {
    std::vector<bool> data; data.reserve(n);
    for (const auto& r : m.records) data.push_back(get(r));
    arrays.emplace_back(p + key, bools(data));
  };
#define I(k) ints(#k, [](const HandAnchorMetric& r) { return r.k; })
#define D(k) floats(#k, [](const HandAnchorMetric& r) { return r.k; })
#define B(k) flags(#k, [](const HandAnchorMetric& r) { return r.k; })
  I(frame); I(pad); D(force); B(inside); D(gap_mm); B(within_delta); I(nearest_sample);
  D(nearest_sample_dist_mm); B(nearest_sample_palmar); B(established); B(established_sentence);
  B(established_grouped); D(cos_normal); B(in_cone); I(nearest_palmar_pad);
  D(nearest_palmar_dist_mm); B(correct_region); B(correct_pad);
#undef I
#undef D
#undef B
  V lists = V::object(), links = V::array(), regions = V::array(), fingers = V::array();
  for (const auto& r : m.records) {
    links.items.push_back(V::string(r.pad_link)); regions.items.push_back(strings(r.regions)); fingers.items.push_back(V::string(r.finger));
  }
  lists.set("pad_link", links); lists.set("regions", regions); lists.set("finger", fingers);
  arrays.emplace_back(p + "lists", umr::unicode_scalar(dumps(lists)));
  arrays.emplace_back(prefix + "frame_has_anchor", bools(m.frame_has_anchor));
  for (const auto& [key, values] : std::vector<std::pair<std::string, const std::optional<std::vector<double>>*>>{
      {"penetration_mm", &m.penetration_mm}, {"penetration_shell_mm", &m.penetration_shell_mm},
      {"penetration_cavity_mm", &m.penetration_cavity_mm}})
    if (*values) arrays.emplace_back(prefix + key, doubles({m.num_frames}, **values));
  V info = V::object(), metric_meta = V::object();
  metric_meta.set("eq15", V::string(m.options.eq15));
  metric_meta.set("penetration_source", m.penetration_source ? V::string(*m.penetration_source) : V{});
  merge(metric_meta, meta);
  info.set("num_frames", integer(m.num_frames)); info.set("delta_c", V::floating(m.options.delta_c));
  info.set("cone_deg", V::floating(m.options.cone_deg)); info.set("name", m.options.name ? V::string(*m.options.name) : V{});
  info.set("meta", metric_meta);
  arrays.emplace_back(prefix + "info", umr::unicode_scalar(dumps(info)));
  return arrays;
}

HandClipMetrics hand_metrics_from_npz(const umr::Cache& arrays, const std::string& prefix, V* meta) {
  const V info = umr::parse_json(umr::unicode_scalar_text(array(arrays, prefix + "info")));
  HandClipMetrics m;
  m.num_frames = index(member(info, "num_frames"));
  m.options.delta_c = number(member(info, "delta_c")); m.options.cone_deg = number(member(info, "cone_deg"));
  const auto& name = member(info, "name"); if (name.kind != V::Kind::Null) m.options.name = text(name);
  V metric_meta = V::object();
  if (const auto* p = info.find("meta"); p && p->kind != V::Kind::Null) metric_meta = *p;
  need(metric_meta.kind == V::Kind::Object, "metric meta must be an object");
  if (const auto* p = metric_meta.find("eq15")) m.options.eq15 = text(*p);
  if (const auto* p = metric_meta.find("penetration_source"); p && p->kind != V::Kind::Null) m.penetration_source = text(*p);
  if (meta) *meta = metric_meta;
  const std::string p = prefix + "records_";
  const auto& frame = array(arrays, p + "frame");
  need(frame.shape.size() == 1, "metric records rank"); const std::size_t n = frame.shape[0];
  m.records.resize(n);
  auto ints = [&](const char* key, auto set) {
    auto a = umr::contiguous_array(array(arrays, p + key));
    need(a.shape == std::vector<std::size_t>{n} && a.dtype.size() >= 3 && a.dtype[1] == 'i' && a.itemsize == 8,
         "metric integer column " + std::string(key));
    const bool swap = (a.dtype[0] == '>' && std::endian::native == std::endian::little) ||
                      (a.dtype[0] == '<' && std::endian::native == std::endian::big);
    for (std::size_t i = 0; i < n; ++i) {
      const auto x = detail::numeric_bytes<std::int64_t>(a.data + i * 8, swap);
      need(x >= 0 && std::uint64_t(x) <= std::numeric_limits<std::size_t>::max(), "negative metric index");
      set(m.records[i], static_cast<std::size_t>(x));
    }
  };
  auto floats = [&](const char* key, auto set) {
    const auto values = numbers(array(arrays, p + key), n);
    for (std::size_t i = 0; i < n; ++i) set(m.records[i], values[i]);
  };
  auto flags = [&](const char* key, auto set) {
    const auto& a = array(arrays, p + key);
    need(a.dtype == "|b1", "metric bool column " + std::string(key));
    const auto values = numbers(a, n);
    for (std::size_t i = 0; i < n; ++i) set(m.records[i], values[i] != 0);
  };
#define I(k) ints(#k, [](HandAnchorMetric& r, std::size_t x) { r.k = x; })
#define D(k) floats(#k, [](HandAnchorMetric& r, double x) { r.k = x; })
#define B(k) flags(#k, [](HandAnchorMetric& r, bool x) { r.k = x; })
  I(frame); I(pad); D(force); B(inside); D(gap_mm); B(within_delta); I(nearest_sample);
  D(nearest_sample_dist_mm); B(nearest_sample_palmar); B(established); B(established_sentence);
  B(established_grouped); D(cos_normal); B(in_cone); I(nearest_palmar_pad);
  D(nearest_palmar_dist_mm); B(correct_region); B(correct_pad);
#undef I
#undef D
#undef B
  const auto lists = umr::parse_json(umr::unicode_scalar_text(array(arrays, p + "lists")));
  for (const char* key : {"pad_link", "regions", "finger"})
    need(member(lists, key).kind == V::Kind::Array && member(lists, key).items.size() == n, "metric list column length");
  for (std::size_t i = 0; i < n; ++i) {
    auto& r = m.records[i];
    r.pad_link = text(member(lists, "pad_link").items[i]); r.finger = text(member(lists, "finger").items[i]);
    const auto& regions = member(lists, "regions").items[i]; need(regions.kind == V::Kind::Array, "regions must be lists");
    for (const auto& region : regions.items) r.regions.push_back(text(region));
  }
  const auto mask = numbers(array(arrays, prefix + "frame_has_anchor"), m.num_frames);
  for (double x : mask) m.frame_has_anchor.push_back(x != 0);
  for (auto [key, dst] : std::vector<std::pair<std::string, std::optional<std::vector<double>>*>>{
       {"penetration_mm", &m.penetration_mm}, {"penetration_shell_mm", &m.penetration_shell_mm}, {"penetration_cavity_mm", &m.penetration_cavity_mm}})
    if (const auto* a = find_array(arrays, prefix + key)) *dst = numbers(*a, m.num_frames);
  validate_metrics(m);
  return m;
}

V hand_bench_method_info(const HandBenchMethod& method) {
  const auto& r = method.result;
  const std::size_t T = r.q.rows();
  need(method.info.kind == V::Kind::Object && std::isfinite(method.seconds) && method.seconds >= 0, "invalid method info/duration");
  V info = V::object(), timing = V::object(), diag = V::object();
  timing.set("init_s", V::floating(r.initialization_seconds)); timing.set("setup_s", V::floating(std::max(0.,r.preparation_seconds-r.initialization_seconds)));
  timing.set("compile_s", V::floating(0)); timing.set("solve_s", V::floating(r.solve_seconds));
  timing.set("filter_s", V::floating(r.filter_seconds));
  if (!r.polished_frames.empty() || r.polish_seconds != 0) timing.set("polish_s", V::floating(r.polish_seconds));
  if (r.surface_result || r.surface_seconds != 0) {
    timing.set("surface_s", V::floating(r.surface_seconds));
    // The diagnostics helper supplies the setting-dependent stage names.
    timing.set("surface_parts", r.surface_result?r.surface_result->timing:V::object());
  }
  if(r.keypoint_result&&!r.raw_frames.empty())timing.set("prior_solve_s",V::floating(r.prior_solve_seconds));
  if(r.solve_seconds_last_round)timing.set("solve_s_last_round",V::floating(*r.solve_seconds_last_round));
  timing.set("score_s", V::floating(0)); timing.set("total_s", V::floating(method.seconds));
  if (r.window_frames_solved || r.window_segments || r.window_unsettled) {
    V window = V::object(); window.set("frames_solved", integer(r.window_frames_solved));
    window.set("segments", integer(r.window_segments)); window.set("unsettled", integer(r.window_unsettled)); timing.set("window", window);
  }
  const bool keypoints = method.name == "interaction_mesh";
  if (keypoints) {
    timing = V::object();
    timing.set("prep_s", V::floating(r.preparation_seconds)); timing.set("topology_s", V::floating(r.keypoint_result?r.keypoint_result->topology_seconds:0));
    timing.set("compile_s", V::floating(0)); timing.set("scan_s", V::floating(r.keypoint_result?r.keypoint_result->scan_seconds:r.solve_seconds));
    timing.set("filter_s", V::floating(r.filter_seconds)); timing.set("solve_s", V::floating(r.solve_seconds));
    timing.set("total_s", V::floating(method.seconds));
    if (r.keypoint_result) {
      const auto& kp = *r.keypoint_result;
      diag.set("stage1_iters_mean", V::floating(mean(kp.stage1_iterations)));
      diag.set("stage2_iters_mean", V::floating(mean(kp.stage2_iterations)));
      // The cap is a setting rather than a property of the observed iterations.
      // Main can supply it when it retains InteractionMeshSettings.
      diag.set("stage2_capped_frac", T <= 1 ? V::floating(0) : V{});
      diag.set("solver_pen_mm_max", kp.penetration_mm.empty() ? V{} : V::floating(*std::max_element(kp.penetration_mm.begin(), kp.penetration_mm.end())));
      diag.set("object_parts", V{});
    }
  } else {
    diag.set("frames", integer(r.raw_frames.size())); diag.set("num_iterations", integer(1));
    diag.set("has_object", V::logical(true));
    for (const char* k : {"human_depth_mm_median", "human_depth_mm_p90", "human_depth_mm_max",
        "human_depth_mm_median_anchor_frames", "human_depth_frac_gt_delta_max", "q_init_reject_frac",
        "q_init_pen_reject_frac", "q_init_depth_mm_median", "solution_depth_mm_median", "hard_allow_mm_median"}) diag.set(k, V{});
    double feasible = 0, iterations = 0;
    for (const auto& f : r.raw_frames) { feasible += f.solve.result.evaluation.violation <= 0; iterations += f.solve.result.iterations; }
    const auto count = r.raw_frames.size();
    const double fraction = count ? feasible / count : nan;
    diag.set("all_rejected_frac", V::floating(0)); diag.set("all_rejected_iterations_per_frame", V::floating(0));
    diag.set("feasible_frames", V::floating(fraction)); diag.set("iterations_mean", V::floating(count ? iterations / count : nan));
    std::string variant = method.name == "contact_frax" ? "fast" : method.name == "contact_surface" ? "surface" : method.name == "contact_surface_strict" ? "surface_strict" : method.name;
    diag.set("frax_variant", V::string(variant)); diag.set("merit_vs_card_total_maxrel", V{});
    info.set("human_penetration_mm_max", V{}); info.set("feasible_frames", V::floating(fraction));
    info.set("all_rejected_iterations", V::floating(0));
  }
  if (r.surface_result) {
    const auto& s = r.surface_result->stats;
    V surface = V::object(); surface.set("depth_mm_max_before", V::floating(s.depth_mm_max_before));
    surface.set("depth_mm_max_after", V::floating(s.depth_mm_max_after)); surface.set("depth_mm_mean_before", V::floating(s.depth_mm_mean_before));
    surface.set("depth_mm_mean_after", V::floating(s.depth_mm_mean_after));
    if (s.skipped_far_frac != 0) surface.set("skipped_far_frac", V::floating(s.skipped_far_frac));
    diag.set("surface_polish", surface);
  }
  info.set("timing", timing); info.set("object_info", V::object()); info.set("diagnostics", diag);
  merge(info, without(method.info, {"q_raw", "q_init", "_state"}));
  auto& final_timing = *info.find("timing");
  const double solve = number(member(final_timing, "solve_s"));
  need(std::isfinite(solve) && solve >= 0, "invalid solve duration");
  if (!final_timing.find("fps")) final_timing.set("fps", V::floating(solve > 0 ? T / solve : INFINITY));
  if (!keypoints && !final_timing.find("seconds_per_frame")) {
    // run_frax adds the prior after the retargeter computes this field;
    // run_pair then replaces solve_s with the sum across rounds.
    double frame_solve = final_timing.find("solve_s_last_round")
      ? number(*final_timing.find("solve_s_last_round")) : solve;
    if (const auto* prior = final_timing.find("prior_solve_s")) frame_solve -= number(*prior);
    final_timing.set("seconds_per_frame", V::floating(frame_solve / std::max<std::size_t>(T, 1)));
  }
  if (keypoints) {
    const auto& object = member(info, "object_info");
    if (const auto* parts = object.find("parts"); parts && parts->kind == V::Kind::Object)
      if (const auto* n = parts->find("parts")) info.find("diagnostics")->set("object_parts", *n);
  }
  V out = V::object(); out.set("summary", method.metrics ? method.metrics->summary() : V{});
  out.set("fps", member(final_timing, "fps")); out.set("seconds", V::floating(method.seconds));
  out.set("solve_seconds", V::floating(solve)); merge(out, info);
  return jsonable(std::move(out));
}

V hand_bench_human_eq18(const std::vector<HandPoints>& surface,
    const std::vector<HandObjectBody>& bodies, const std::vector<std::optional<HandCavitySolid>>& solids,
    const std::optional<std::vector<bool>>& frame_mask, std::optional<std::uint64_t> seed) {
  V out = V::object();
  for (const char* k : {"human_pen_mm_median", "human_pen_mm_median_shell", "human_pen_mm_median_cavity"}) out.set(k, V{});
  if (surface.empty() || surface.front().empty() || bodies.empty()) return out;
  const std::size_t T = surface.size();
  need(!frame_mask || frame_mask->size() == T, "human Eq18 mask frame count");
  need(solids.empty() || solids.size() == bodies.size(), "human Eq18 solids/body count");
  std::vector<double> shell(T), cavity(T), pen(T); bool has_cavity = false;
  for (std::size_t i = 0; i < bodies.size(); ++i) {
    auto p = hand_metrics_penetration(surface, bodies[i], seed);
    need(p.size() == T, "human mesh penetration frame count");
    for (std::size_t t = 0; t < T; ++t) shell[t] = std::max(shell[t], p[t]);
    if (!solids.empty() && solids[i]) {
      has_cavity = true; p = hand_metrics_cavity_penetration(surface, *solids[i], bodies[i].poses);
      for (std::size_t t = 0; t < T; ++t) cavity[t] = std::max(cavity[t], p[t]);
    }
  }
  for (std::size_t t = 0; t < T; ++t) { shell[t] *= 1000; cavity[t] *= 1000; pen[t] = std::max(shell[t], cavity[t]); }
  auto active_median = [&](const std::vector<double>& v) {
    std::vector<double> active; for (std::size_t t = 0; t < T; ++t) if (!frame_mask || (*frame_mask)[t]) active.push_back(v[t]);
    return active.empty() ? V{} : V::floating(median(active));
  };
  out.set("human_pen_mm_median_shell", active_median(shell));
  out.set("human_pen_mm_max_shell", V::floating(*std::max_element(shell.begin(), shell.end())));
  if (has_cavity) {
    out.set("human_pen_mm_median_cavity", active_median(cavity));
    out.set("human_pen_mm_max_cavity", V::floating(*std::max_element(cavity.begin(), cavity.end())));
  }
  out.set("human_pen_mm_median", active_median(pen)); return jsonable(std::move(out));
}
V hand_bench_human_eq18(const PreparedHumanHand& hand, const HandAnchors& anchors,
    const std::vector<HandObjectBody>& bodies, const std::vector<std::optional<HandCavitySolid>>& solids,
    const std::optional<std::vector<bool>>& mask, std::optional<std::uint64_t> seed) {
  if (mask) return hand_bench_human_eq18(hand.surface.vertices, bodies, solids, mask, seed);
  need(anchors.size() == hand.surface.vertices.size(), "human Eq18 anchors frame count");
  std::vector<bool> active(anchors.size());
  for (std::size_t t = 0; t < anchors.size(); ++t) for (const auto& a : anchors[t]) active[t] = active[t] || a.active;
  return hand_bench_human_eq18(hand.surface.vertices, bodies, solids, active, seed);
}

umr::Cache make_hand_bench_clip_arrays(const std::vector<HandBenchMethod>& methods,
    const HandAnchors& anchors, double fps, const V& metadata, const V& anchor_metadata) {
  validate_methods(methods); const std::size_t T = anchors.size();
  need(T && fps > 0 && std::isfinite(fps), "invalid clip length/fps");
  need(metadata.kind == V::Kind::Object && anchor_metadata.kind == V::Kind::Object, "clip/anchor metadata must be objects");
  umr::Cache arrays;
  auto trajectory = [&](const std::string& key, const Eigen::MatrixXd& q, Eigen::Index cols) {
    need(q.rows() == static_cast<Eigen::Index>(T) && q.cols() == cols && cols >= 6 && q.allFinite(), "invalid trajectory " + key);
    arrays.emplace_back(key, matrix(q));
  };
  for (const auto& m : methods) trajectory("q_" + m.name, m.result.q, m.result.q.cols());
  std::vector<std::string> names;
  for (const auto& m : methods) {
    names.push_back(m.name);
    if (m.metrics) {
      need(m.metrics->num_frames == T, "clip/metrics frame count");
      auto metrics = hand_metrics_npz(*m.metrics, "metrics_" + m.name + "_", m.metrics_meta);
      arrays.insert(arrays.end(), std::make_move_iterator(metrics.begin()), std::make_move_iterator(metrics.end()));
    }
    trajectory("q_" + m.name + "_raw", m.result.q_raw, m.result.q.cols());
    trajectory("q_" + m.name + "_init", m.result.q_init, m.result.q.cols());
  }
  for (const auto& m : methods) if (m.left_robot) trajectory("q_" + m.name + "_left_robot", *m.left_robot, m.result.q.cols());
  std::vector<double> c, d, force; std::vector<std::uint8_t> active;
  c.reserve(T * 54); d.reserve(T * 54); force.reserve(T * 18); active.reserve(T * 18);
  for (const auto& frame : anchors) for (const auto& a : frame) {
    need(a.point.allFinite() && a.direction.allFinite() && std::isfinite(a.force) && a.force >= 0, "invalid anchor");
    for (int j = 0; j < 3; ++j) { c.push_back(a.point[j]); d.push_back(a.direction[j]); }
    force.push_back(a.force); active.push_back(a.active);
  }
  std::vector<std::string> regions;
  for (const char* finger : {"thumb", "index", "middle", "ring", "pinky"})
    for (const char* segment : {"proximal", "middle", "distal"}) regions.push_back(std::string(finger) + "_" + segment);
  for (const char* palm : {"palm", "upper_palm", "pinky_base"}) regions.emplace_back(palm);
  arrays.emplace_back("anchors_region_names", umr::unicode_strings(regions));
  arrays.emplace_back("anchors_c", doubles({T, 18, 3}, c)); arrays.emplace_back("anchors_d", doubles({T, 18, 3}, d));
  arrays.emplace_back("anchors_F", doubles({T, 18}, force));
  arrays.emplace_back("anchors_active", numeric_array("|b1", {T, 18}, active));
  arrays.emplace_back("anchors_fps", doubles({}, {fps})); arrays.emplace_back("anchors_meta", umr::unicode_scalar(dumps(anchor_metadata)));
  auto meta = metadata; meta.set("methods", strings(names)); arrays.emplace_back("meta", umr::unicode_scalar(dumps(jsonable(meta))));
  return arrays;
}
V make_hand_bench_clip_row(const V& metadata, const std::vector<HandBenchMethod>& methods) {
  validate_methods(methods); need(metadata.kind == V::Kind::Object, "row must be an object");
  auto row = metadata; V by_name = V::object();
  for (const auto& m : methods) by_name.set(m.name, hand_bench_method_info(m));
  row.set("methods", std::move(by_name)); return jsonable(std::move(row));
}
V save_hand_bench_clip(const std::filesystem::path& npz_path, const std::filesystem::path& row_path,
    const std::vector<HandBenchMethod>& methods, const HandAnchors& anchors, double fps,
    const V& metadata, const V& anchor_metadata, const V& row_metadata) {
  auto arrays = make_hand_bench_clip_arrays(methods, anchors, fps, metadata, anchor_metadata);
  auto row = make_hand_bench_clip_row(row_metadata, methods);
  umr::save_result_npz(npz_path, arrays, true);
  write_text(row_path, dumps(row, true)); return row;
}
std::optional<HandBenchResume> load_hand_bench_clip(const std::filesystem::path& npz_path,
    const std::filesystem::path& row_path, const std::string& key, const std::vector<std::string>& methods,
    const std::optional<std::string>& expected_template, std::string* miss_reason) {
  if (miss_reason) miss_reason->clear();
  try {
    need(std::filesystem::is_regular_file(npz_path) && std::filesystem::is_regular_file(row_path), "missing clip files");
    HandBenchResume hit; hit.row = read_json(row_path);
    need(text(member(hit.row, "settings_key")) == key, "settings key mismatch");
    if (expected_template) need(text(member(hit.row, "hand_template")) == *expected_template, "hand template mismatch");
    const auto& present = member(hit.row, "methods"); need(present.kind == V::Kind::Object, "methods must be an object");
    std::set<std::string> fields;
    for (const auto& m : methods) { need(present.find(m), "missing method " + m); auto selected = metric_fields("metrics_" + m + "_"); fields.insert(selected.begin(), selected.end()); }
    const auto arrays = umr::load_cache_fields(npz_path, fields);
    for (const auto& m : methods) {
      V meta; auto metrics = hand_metrics_from_npz(arrays, "metrics_" + m + "_", &meta);
      if (const auto* frames = hit.row.find("frames")) need(metrics.num_frames == index(*frames), "row/metric frame count mismatch");
      hit.metrics.emplace(m, std::move(metrics)); hit.metrics_meta.emplace(m, std::move(meta));
    }
    return hit;
  } catch (const std::exception& e) {
    if (miss_reason) *miss_reason = e.what();
    return {};
  }
}

std::size_t hand_bench_trajectory_frames(const std::vector<V>& rows) {
  std::map<std::string, std::size_t> per_sequence;
  for (const auto& row : rows) {
    auto& n = per_sequence[text(member(row, "sequence"))]; n = std::max(n, index(member(row, "frames")));
  }
  std::size_t total = 0; for (const auto& p : per_sequence) total += p.second; return total;
}
HandBenchGaps load_hand_bench_gaps(const DexterousHandModel& model, const std::filesystem::path& run_dir,
    const std::vector<V>& rows, const std::vector<std::string>& methods) {
  std::map<std::string, std::map<std::string, std::string>> by_sequence;
  for (const auto& row : rows) by_sequence[text(member(row, "sequence"))][side(row)] = text(member(row, "clip"));
  std::set<std::string> fields; for (const auto& m : methods) fields.insert("q_" + m);
  HandBenchGaps out;
  for (const auto& [sequence, sides] : by_sequence) {
    (void)sequence;
    if (!sides.count("right") || !sides.count("left")) continue;
    const auto right = umr::load_cache_fields(run_dir / (sides.at("right") + ".npz"), fields);
    const auto left = umr::load_cache_fields(run_dir / (sides.at("left") + ".npz"), fields);
    for (const auto& m : methods) {
      const auto qr = load_matrix(array(right, "q_" + m)), ql = load_matrix(array(left, "q_" + m));
      out[m].push_back(hand_capsule_gap_mm(hand_float_capsules(model, qr, false), hand_float_capsules(model, ql, true)));
    }
  }
  return out;
}

HandBenchSummary make_hand_bench_summary(const std::vector<V>& rows, const HandBenchMetrics& metrics,
    const HandBenchSummaryOptions& options, const HandBenchGaps& gaps) {
  need(!options.methods.empty() && options.settings.kind == V::Kind::Object, "summary methods/settings");
  std::set<std::string> unique;
  std::vector<V> results; std::vector<std::string> labels; V json_results = V::object(), fps = V::object();
  const auto trajectory_frames = hand_bench_trajectory_frames(rows);
  std::size_t frames = 0; std::set<std::string> templates;
  for (const auto& row : rows) { frames += index(member(row, "frames")); templates.insert(text(member(row, "hand_template"))); }
  for (const auto& m : options.methods) {
    need(unique.insert(m).second, "duplicate summary method");
    const auto it = metrics.find(m); need(it != metrics.end() && it->second.size() == rows.size(), "summary metric/row alignment for " + m);
    for (const auto& mc : it->second) validate_metrics(mc);
    results.push_back(aggregate_hand_metrics(it->second)); labels.push_back(label(options, m));
    json_results.set(m, without(results.back(), {"per_clip"}));
    double seconds = 0; for (const auto& row : rows) seconds += number(member(member(member(row, "methods"), m), "solve_seconds"));
    fps.set(m, V::floating(trajectory_frames / std::max(1e-12, seconds)));
  }
  static const std::map<std::string, std::string> datasets{{"grab", "GRAB"}, {"arctic", "ARCTIC"}, {"oakink2", "OakInk2"}};
  static const std::map<std::string, std::string> robots{{"sharpa_wave", "SHARPA Wave"}, {"unitree_dex5", "Unitree Dex5-1"}};
  const auto title = [](const std::string& value, const std::string& override, const auto& names) {
    const auto it = names.find(value); return override.empty() ? (it == names.end() ? value : it->second) : override;
  };
  const bool two_hand = trajectory_frames != frames;
  std::string description = std::to_string(rows.size()) + " clips, " + std::to_string(frames) + " frames";
  if (two_hand) description += " (" + std::to_string(trajectory_frames) + " trajectory frames: a two-hand time step counts once)";
  description += "; hand template(s) " + join(std::vector<std::string>(templates.begin(), templates.end()), ", ")
    + "; frax: CPU, one thread, JIT compilation excluded from FPS.";
  std::vector<std::string> md{"# " + title(options.dataset, options.dataset_title, datasets) + " -> "
    + title(options.robot, options.robot_title, robots) + ": dexterous retargeting (frax)", "", description, ""};
  append_table(md, labels, results);
  const std::string fps_label = two_hand ? "FPS (trajectory frames / solve s of both hands; a two-hand time step is one frame)" : "FPS (frames / solve s)";
  std::vector<std::string> fps_cells;
  for (const auto& m : options.methods) fps_cells.push_back(fmt(fps.find(m), "fps"));
  md.push_back("| " + fps_label + " | " + join(fps_cells, " | ") + " |");
  if (std::set<std::string>(options.sides.begin(), options.sides.end()).size() > 1) {
    std::vector<V> per; std::vector<std::string> per_labels;
    for (const auto& m : options.methods) for (const char* hand : {"right", "left"}) {
      std::vector<HandClipMetrics> selected;
      for (std::size_t i = 0; i < rows.size(); ++i) if (side(rows[i]) == hand) selected.push_back(metrics.at(m)[i]);
      per.push_back(aggregate_hand_metrics(selected)); per_labels.push_back(label(options, m) + " " + hand);
    }
    md.insert(md.end(), {"", "Per hand:", ""}); append_table(md, per_labels, per);
    for (const auto& m : options.methods) {
      const auto it = gaps.find(m); if (it == gaps.end() || it->second.empty()) continue;
      std::size_t n = 0, overlap = 0, deep = 0; double minimum = INFINITY;
      for (const auto& clip : it->second) { need(clip.size() && clip.allFinite(), "invalid hand gaps");
        for (Eigen::Index i = 0; i < clip.size(); ++i) { ++n; overlap += clip[i] < 0; deep += clip[i] < -5; minimum = std::min(minimum, clip[i]); }
      }
      const bool paired = options.pair_rounds && (!options.paired_methods || std::find(options.paired_methods->begin(), options.paired_methods->end(), m) != options.paired_methods->end());
      const std::string how = paired ? "two-hand solve, " + std::to_string(options.pair_rounds) + " rounds" : "the hands are solved independently";
      md.push_back(""); md.push_back(label(options, m) + ": hand-hand gap over " + std::to_string(it->second.size())
        + " two-hand clips: frames with overlap " + fmt(100.0 * overlap / n, "fps") + "%, overlap > 5 mm "
        + fmt(100.0 * deep / n, "fps") + "%, deepest " + fmt(std::max(0.0, -minimum), "fps")
        + " mm (collision capsules; " + how + ").");
    }
  }
  V payload = V::object(), settings = options.settings, clips = V::array();
  settings.set("methods", strings(options.methods)); settings.set("num_clips", integer(rows.size()));
  settings.set("manifest", options.manifest ? V::string(*options.manifest) : V{});
  for (const auto& row : rows) clips.items.push_back(without(row, {"settings"}));
  payload.set("settings", settings); payload.set("fps", fps); payload.set("results", json_results); payload.set("clips", clips);
  return {jsonable(std::move(payload)), join(md, "\n") + "\n"};
}
void save_hand_bench_summary(const std::filesystem::path& json_path,
    const std::filesystem::path& markdown_path, const HandBenchSummary& summary) {
  write_text(json_path, dumps(jsonable(summary.payload), true)); write_text(markdown_path, summary.markdown);
}
} // namespace htmr::emr
