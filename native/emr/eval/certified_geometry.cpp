#include "certified_geometry.hpp"
#include "emr/config/registry.hpp"
#include "emr/dexterous/bench_input.hpp"
#include "emr/dexterous/bench_options.hpp"
#include "emr/dexterous/bench_output.hpp"
#include "umr/kdtree.hpp"
#include "umr/unicode.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <atomic>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <numbers>
#include <numeric>
#include <openssl/evp.h>
#include <set>
#include <sstream>
#include <unistd.h>

namespace htmr::emr {
// Native ATen exact per-face sum, already supplied by dexterous-contact.
std::vector<bool> hand_contact_winding(const HandPoints &, const HandMesh &);
namespace {
namespace fs = std::filesystem;
using J = umr::Value;
using V = Eigen::Vector3d;
using Clock = std::chrono::steady_clock;
void need(bool b, const std::string &why) {
  if (!b)
    throw std::invalid_argument("certified geometry: " + why);
}
J integer(size_t n) { return J::integer(std::to_string(n)); }
double number(const J &v) {
  if (v.kind == J::Kind::Float)
    return v.real;
  if (v.kind == J::Kind::Integer)
    return std::stod(v.text);
  throw std::invalid_argument("certified geometry: expected number");
}
const J &member(const J &v, const std::string &k) {
  auto p = v.find(k);
  need(p, "missing JSON member " + k);
  return *p;
}
const umr::Array *find(const umr::Cache &c, const std::string &k) {
  for (auto &[key, a] : c)
    if (key == k)
      return &a;
  return nullptr;
}
const umr::Array &field(const umr::Cache &c, const std::string &k) {
  auto p = find(c, k);
  need(p, "missing array " + k);
  return *p;
}
J read_json(const fs::path &p) {
  std::ifstream f(p);
  need(bool(f), "cannot read " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
}
std::atomic<uint64_t> serial{0};
fs::path temporary(const fs::path &p) {
  return p.string() + ".tmp" + std::to_string(getpid()) + "_" +
         std::to_string(serial++);
}
void write_json(const fs::path &p, const J &j) {
  auto tmp = temporary(p);
  try {
    std::ofstream f(tmp);
    f << j.json() << '\n';
    f.close();
    if (!f)
      throw std::runtime_error("cannot write " + p.string());
    fs::rename(tmp, p);
  } catch (...) {
    std::error_code ec;
    fs::remove(tmp, ec);
    throw;
  }
}
void write_npz(const fs::path &p, const umr::Cache &c) {
  auto tmp = temporary(p);
  tmp += ".npz";
  try {
    umr::save_cache(tmp, c, true);
    fs::rename(tmp, p);
  } catch (...) {
    std::error_code ec;
    fs::remove(tmp, ec);
    throw;
  }
}
fs::path repository() {
  if (auto p = std::getenv("HTMR_EMR_ROOT"); p && *p)
    return fs::absolute(p);
  // Match the CLI's installed-layout discovery before the compile-time source
  // fallback. An explicit root above remains authoritative; emr_roots still
  // applies EMR_CONFIG_DIR and the other per-directory environment overrides.
  std::error_code ec;
  auto executable = fs::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    auto installed = (executable.parent_path() / "../share/htmr").lexically_normal();
    if (fs::is_directory(installed / "configs/emr", ec) && !ec)
      return installed;
  }
#ifdef HTMR_EMR_SOURCE_ROOT
  return fs::path(HTMR_EMR_SOURCE_ROOT);
#else
  // __FILE__ is an absolute source path in the normal CMake build.
  auto p = fs::absolute(fs::path(__FILE__)).parent_path();
  for (; !p.empty() && p != p.root_path(); p = p.parent_path())
    if (fs::is_directory(p / "configs/emr"))
      return p;
  p = fs::current_path();
  for (; !p.empty() && p != p.root_path(); p = p.parent_path())
    if (fs::is_directory(p / "configs/emr"))
      return p;
  return fs::current_path();
#endif
}
fs::path resolve(const fs::path &p) {
  return p.is_absolute() ? p : repository() / p;
}
char kind(const umr::Array &a) {
  need(a.dtype.size() >= 2, "invalid dtype");
  return a.dtype[1];
}
bool numeric(const umr::Array &a) {
  return std::string("fiub").find(kind(a)) != std::string::npos;
}
// Read arbitrary supported endian/strided scalar arrays without alignment
// casts.
uint64_t bits(const std::byte *p, size_t n, bool big) {
  need(n <= 8, "unsupported numeric itemsize");
  uint64_t v = 0;
  for (size_t i = 0; i < n; ++i)
    v |= uint64_t(std::to_integer<uint8_t>(p[i]))
         << (8 * (big ? n - 1 - i : i));
  return v;
}
long double scalar(const umr::Array &a, size_t i) {
  auto u = bits(a.data + i * a.itemsize, a.itemsize, a.dtype[0] == '>');
  switch (kind(a)) {
  case 'b':
    return u != 0;
  case 'u':
    return u;
  case 'i':
    if (a.itemsize < 8 && (u & (uint64_t(1) << (a.itemsize * 8 - 1))))
      u |= (~uint64_t(0)) << (a.itemsize * 8);
    return std::bit_cast<int64_t>(u);
  case 'f':
    if (a.itemsize == 8)
      return std::bit_cast<double>(u);
    if (a.itemsize == 4)
      return std::bit_cast<float>(uint32_t(u));
    if (a.itemsize == 2) {
      auto sign = u >> 15, ex = (u >> 10) & 31, frac = u & 1023;
      double d = ex == 31 ? (frac ? NAN : INFINITY)
                 : ex     ? std::ldexp(1. + double(frac) / 1024., int(ex) - 15)
                          : std::ldexp(double(frac), -24);
      return sign ? -d : d;
    }
  }
  throw std::invalid_argument("certified geometry: unsupported dtype " +
                              a.dtype);
}
std::vector<double> doubles(const umr::Array &a) {
  need(numeric(a), "expected numeric array");
  auto c = umr::contiguous_array(a);
  std::vector<double> v(c.nbytes / c.itemsize);
  for (size_t i = 0; i < v.size(); ++i)
    v[i] = double(scalar(c, i));
  return v;
}
template <class T>
umr::Array array(const std::vector<T> &v, std::vector<size_t> shape,
                 const std::string &dtype) {
  std::vector<std::byte> b(v.size() * sizeof(T));
  if (!b.empty())
    std::memcpy(b.data(), v.data(), b.size());
  return umr::make_array(dtype, std::move(shape), false, std::move(b));
}
umr::Array real_array(const std::vector<double> &v, std::vector<size_t> shape) {
  return array(v, std::move(shape), "<f8");
}
std::string label(std::string s) {
  if (s.ends_with(".npz"))
    s.resize(s.size() - 4);
  std::replace(s.begin(), s.end(), '/', '_');
  return s;
}
struct Options {
  std::string mode, out, run, hand_template = "subject", pen_fill = "cavity";
  std::vector<std::string> clips, methods{"contact_frax", "contact_surface"},
      compare;
  int count = 100;
  bool help = false;
};
Options parse(int argc, char **argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], inline_value;
    bool equal = false;
    if (auto p = key.find('='); p != std::string::npos) {
      inline_value = key.substr(p + 1);
      key.resize(p);
      equal = true;
    }
    auto one = [&]() {
      if (equal)
        return inline_value;
      need(i + 1 < argc, "missing value for " + key);
      return std::string(argv[++i]);
    };
    auto many = [&]() {
      std::vector<std::string> v;
      if (equal)
        v.push_back(inline_value);
      else
        while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
          v.emplace_back(argv[++i]);
      need(!v.empty(), "missing values for " + key);
      return v;
    };
    if (key == "--help" || key == "-h")
      o.help = true;
    else if (key == "--mode")
      o.mode = one();
    else if (key == "--out")
      o.out = one();
    else if (key == "--run-dir")
      o.run = one();
    else if (key == "--hand-template")
      o.hand_template = one();
    else if (key == "--pen-fill")
      o.pen_fill = one();
    else if (key == "--clips")
      o.clips = many();
    else if (key == "--methods")
      o.methods = many();
    else if (key == "--compare") {
      need(!equal && i + 2 < argc, "--compare needs two directories");
      o.compare = {argv[i + 1], argv[i + 2]};
      i += 2;
    } else if (key == "--num-clips") {
      auto s = one();
      auto [p, e] = std::from_chars(s.data(), s.data() + s.size(), o.count);
      need(e == std::errc() && p == s.data() + s.size(), "invalid --num-clips");
    } else
      throw std::invalid_argument("unrecognized argument: " + key);
  }
  if (o.help)
    return o;
  need(o.mode.empty() || o.mode == "exact" || o.mode == "certified",
       "--mode must be exact or certified");
  need(o.pen_fill == "cavity" || o.pen_fill == "none",
       "--pen-fill must be cavity or none");
  need(o.hand_template == "subject" || o.hand_template == "mean" ||
           o.hand_template == "auto",
       "invalid --hand-template");
  need(!o.compare.empty() || (!o.mode.empty() && !o.out.empty()),
       "--mode and --out are required unless --compare is given");
  return o;
}
struct Environment {
  std::string key;
  std::optional<std::string> old;
  Environment(const char *k, const std::string &v) : key(k) {
    if (auto p = std::getenv(k))
      old = p;
    if (setenv(k, v.c_str(), 1))
      throw std::runtime_error("cannot set " + key);
  }
  ~Environment() {
    if (old)
      setenv(key.c_str(), old->c_str(), 1);
    else
      unsetenv(key.c_str());
  }
};
HandAnchors stored_anchors(const umr::Cache &c) {
  auto &active = field(c, "anchors_active");
  need(active.shape.size() == 2 && active.shape[1] == 18,
       "stored anchors must have 18 regions");
  auto T = active.shape[0];
  for (auto key : {"anchors_c", "anchors_d"})
    need(field(c, key).shape == std::vector<size_t>({T, 18, 3}),
         "stored anchor shape " + std::string(key));
  need(field(c, "anchors_F").shape == active.shape,
       "stored anchor force shape");
  if (auto names = find(c, "anchors_region_names")) {
    std::vector<std::string> expected;
    for (auto f : {"thumb", "index", "middle", "ring", "pinky"})
      for (auto s : {"proximal", "middle", "distal"})
        expected.emplace_back(std::string(f) + "_" + s);
    for (auto s : {"palm", "upper_palm", "pinky_base"})
      expected.emplace_back(s);
    need(certified::arrays_equal(*names, umr::unicode_strings(expected)),
         "unsupported stored anchor region order");
  }
  auto p = doubles(field(c, "anchors_c")), d = doubles(field(c, "anchors_d")),
       f = doubles(field(c, "anchors_F")), a = doubles(active);
  HandAnchors anchors(T);
  for (size_t t = 0; t < T; ++t)
    for (size_t r = 0; r < 18; ++r) {
      size_t k = t * 18 + r;
      auto &out = anchors[t][r];
      out.active = a[k] != 0;
      if (!out.active)
        continue;
      out.point = V(p[k * 3], p[k * 3 + 1], p[k * 3 + 2]);
      out.direction = V(d[k * 3], d[k * 3 + 1], d[k * 3 + 2]);
      out.force = f[k];
      need(out.point.allFinite() && out.direction.allFinite() &&
               std::isfinite(out.force) && out.force >= 0,
           "invalid stored anchor");
      // ContactAnchors.from_npz_dict -> __post_init__ normalizes once.
      double norm = std::sqrt((out.direction[0] * out.direction[0] +
                               out.direction[1] * out.direction[1]) +
                              out.direction[2] * out.direction[2]);
      out.direction /= std::max(norm, 1e-12);
    }
  return anchors;
}
Eigen::MatrixXd trajectory(const umr::Array &a, size_t frames) {
  need(a.shape.size() == 2 && a.shape[0] == frames && a.shape[1] >= 6,
       "stored trajectory frame/DoF shape");
  auto d = doubles(a);
  Eigen::MatrixXd q(a.shape[0], a.shape[1]);
  for (size_t i = 0; i < a.shape[0]; ++i)
    for (size_t j = 0; j < a.shape[1]; ++j)
      q(i, j) = d[i * a.shape[1] + j];
  need(q.allFinite(), "nonfinite stored trajectory");
  return q;
}
umr::Cache anchor_arrays(const HandAnchors &anchors, double fps,
                         const J &metadata) {
  std::vector<double> p, d, f;
  std::vector<uint8_t> active;
  std::vector<std::string> names;
  for (auto finger : {"thumb", "index", "middle", "ring", "pinky"})
    for (auto segment : {"proximal", "middle", "distal"})
      names.emplace_back(std::string(finger) + "_" + segment);
  for (auto palm : {"palm", "upper_palm", "pinky_base"})
    names.emplace_back(palm);
  for (auto &frame : anchors)
    for (auto &a : frame) {
      for (int j = 0; j < 3; ++j) {
        p.push_back(a.point[j]);
        d.push_back(a.direction[j]);
      }
      f.push_back(a.force);
      active.push_back(a.active);
    }
  size_t T = anchors.size();
  return {
      {"anchors_region_names", umr::unicode_strings(names)},
      {"anchors_c", real_array(p, {T, 18, 3})},
      {"anchors_d", real_array(d, {T, 18, 3})},
      {"anchors_F", real_array(f, {T, 18})},
      {"anchors_active", array(active, {T, 18}, "|b1")},
      {"anchors_fps", real_array({fps}, {})},
      {"anchors_meta", umr::unicode_scalar(dexterous::bench_json(metadata))}};
}
void run(const Options &o) {
  Environment mode("EMR_CERTIFIED_GEOMETRY", o.mode == "certified" ? "1" : "0");
  certified::ScopedMode geometry_mode(o.mode == "certified");
  struct Threads {
    int old = at::get_num_threads();
    Threads() { at::set_num_threads(1); }
    ~Threads() { at::set_num_threads(old); }
  } threads;
  auto roots = emr_roots(repository());
  auto out = resolve(o.out);
  fs::create_directories(out);
  auto timings_path = out / "timings.json";
  auto timings =
      fs::is_regular_file(timings_path) ? read_json(timings_path) : J::object();
  need(timings.kind == J::Kind::Object, "timings.json must be an object");
  auto seqs = o.clips;
  if (seqs.empty()) {
    auto manifest = read_json(roots.config / "datasets/grab_manifest.json");
    const auto &sequences = member(manifest, "sequences");
    need(sequences.kind == J::Kind::Array,
         "manifest sequences must be an array");
    for (auto &s : sequences.items) {
      need(s.kind == J::Kind::String, "invalid manifest sequence");
      seqs.push_back(s.text);
    }
    size_t stop =
        o.count < 0
            ? size_t(std::max<int64_t>(0, int64_t(seqs.size()) + o.count))
            : std::min(seqs.size(), size_t(o.count));
    seqs.resize(stop);
  }
  std::optional<HandMetricsModel> robot;
  for (size_t i = 0; i < seqs.size(); ++i) {
    auto lab = label(seqs[i]);
    if (timings.find(lab) && fs::is_regular_file(out / (lab + ".npz")))
      continue;
    DexterousBenchInputOptions input;
    input.repository_root = repository();
    input.anchor_cache = false;
    input.hand_template = o.hand_template;
    input.pen_fill = o.pen_fill;
    // ScopedMode installs the certified weights callback in bench_input;
    // exact mode takes its unchanged native path. Both extract without cache.
    auto ep = prepare_dexterous_bench_input(seqs[i], input);
    // bench_input already performs the extra ContactAnchors construction that
    // the checker performs after anchors_from_source; do not normalize twice.
    auto metadata = ep.grading_anchor_metadata;
    std::erase_if(metadata.entries, [](const auto &entry) {
      return entry.first == "grab_sequence" || entry.first == "threshold";
    });
    auto arrays = anchor_arrays(ep.grading_anchors, 30., metadata);
    J record = J::object(), scores = J::object();
    record.set("frames", integer(ep.grading_anchors.size()));
    record.set("load_s", J::floating(ep.load_seconds));
    record.set("extract_s", J::floating(ep.anchor_seconds));
    auto run_path =
        o.run.empty() ? fs::path{} : resolve(o.run) / (lab + ".npz");
    if (!run_path.empty() && fs::is_regular_file(run_path)) {
      auto stored = umr::load_cache(run_path);
      auto anchors = stored_anchors(stored);
      need(anchors.size() == ep.grading_anchors.size(),
           "run/episode frame mismatch");
      for (auto &m : o.methods)
        if (auto a = find(stored, "q_" + m)) {
          auto q = trajectory(*a, anchors.size());
          if (!robot)
            robot = prepare_hand_metrics_model(
                load_hand_robot_spec(roots.config / "robots/sharpa_wave.json",
                                     roots.assets),
                HandMetricsPrecision::CheckerFloat32);
          HandMetricsOptions options;
          options.name = lab;
          auto start = Clock::now();
          auto metrics =
              evaluate_hand_clip(*robot, q, anchors, ep.scene.contact.bodies,
                                 ep.metric_solids, options);
          scores.set(
              m,
              J::floating(
                  std::chrono::duration<double>(Clock::now() - start).count()));
          auto data = hand_metrics_npz(metrics, "metrics_" + m + "_");
          arrays.insert(arrays.end(), std::make_move_iterator(data.begin()),
                        std::make_move_iterator(data.end()));
        }
    }
    record.set("score_s", scores);
    write_npz(out / (lab + ".npz"), arrays);
    timings.set(lab, record);
    write_json(timings_path, timings);
    std::cout << '[' << i + 1 << '/' << seqs.size() << "] " << lab << ": "
              << ep.grading_anchors.size() << " f, extract " << std::fixed
              << std::setprecision(1) << ep.anchor_seconds << "s, score ";
    bool first = true;
    for (auto &[m, s] : scores.entries) {
      if (!first)
        std::cout << ", ";
      first = false;
      std::cout << m << ' ' << number(s) << 's';
    }
    std::cout << std::endl;
  }
}
} // namespace

int certified_geometry_main(int argc, char **argv) {
  try {
    auto o = parse(argc, argv);
    if (o.help) {
      std::cout
          << "Time/check uncached GRAB contact extraction and "
             "stored-trajectory scoring.\n"
             "Usage: check-certified-geometry --mode {exact,certified} --out "
             "DIR\n"
             "       [--clips SEQUENCE ...] [--num-clips 100] [--hand-template "
             "subject]\n"
             "       [--run-dir DIR] [--methods contact_frax contact_surface "
             "...]\n"
             "       [--pen-fill {cavity,none}]\n"
             "       check-certified-geometry --compare A B [--run-dir DIR]\n"
             "Paths are repository-relative; HTMR_EMR_ROOT overrides the "
             "repository.\n"
             "EMR_GRAB_DIR / EMR_MANO_DIR select source data and models.\n";
      return 0;
    }
    if (!o.compare.empty()) {
      auto report = certified::compare_directories(
          resolve(o.compare[0]), resolve(o.compare[1]),
          emr_roots(repository()).cache / "grab_anchors",
          o.run.empty() ? std::optional<fs::path>{} : resolve(o.run));
      std::cout << report.report;
      return 0; // reference reports mismatches, does not fail
    }
    run(o);
    return 0;
  } catch (const std::invalid_argument &e) {
    std::cerr << "check-certified-geometry: " << e.what() << '\n';
    return 2;
  } catch (const std::exception &e) {
    std::cerr << "check-certified-geometry: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr

namespace htmr::emr::certified {
namespace {
std::vector<uint32_t> string_item(const umr::Array &a, size_t i) {
  std::vector<uint32_t> out;
  auto p = a.data + i * a.itemsize;
  if (kind(a) == 'U')
    for (size_t j = 0; j < a.itemsize; j += 4)
      out.push_back(uint32_t(bits(p + j, 4, a.dtype[0] == '>')));
  else
    for (size_t j = 0; j < a.itemsize; ++j)
      out.push_back(std::to_integer<uint8_t>(p[j]));
  while (!out.empty() && out.back() == 0)
    out.pop_back();
  return out;
}
void note(J &diff, const std::string &key, const umr::Array &a,
          const umr::Array &b) {
  double d = INFINITY;
  if (numeric(a) && numeric(b) && a.shape == b.shape) {
    auto x = doubles(a), y = doubles(b);
    d = 0;
    for (size_t i = 0; i < x.size(); ++i) {
      double v = std::abs(x[i] - y[i]);
      if (!std::isnan(v))
        d = std::max(d, v);
    }
  }
  auto old = diff.find(key);
  diff.set(key, J::floating(std::max(old ? number(*old) : 0., d)));
}
void mismatch(J &list, const std::string &label,
              const std::vector<std::string> &keys) {
  if (keys.empty())
    return;
  auto row = J::array(), names = J::array();
  for (size_t i = 0; i < std::min<size_t>(4, keys.size()); ++i)
    names.items.push_back(J::string(keys[i]));
  row.items = {J::string(label), names};
  list.items.push_back(row);
}
std::string python_repr(const std::string &value) {
  char quote = value.find('\'') != std::string::npos &&
                       value.find('"') == std::string::npos
                   ? '"'
                   : '\'';
  std::string out(1, quote);
  for (unsigned char c : value) {
    if (c == quote || c == '\\') {
      out += '\\';
      out += char(c);
    } else if (c == '\n')
      out += "\\n";
    else if (c == '\r')
      out += "\\r";
    else if (c == '\t')
      out += "\\t";
    else if (c < 32 || c == 127) {
      const char *h = "0123456789abcdef";
      out += "\\x";
      out += h[c >> 4];
      out += h[c & 15];
    } else
      out += char(c);
  }
  return out + quote;
}
std::string first_five(const J &j) {
  std::string out = "[";
  for (size_t i = 0; i < std::min<size_t>(5, j.items.size()); ++i) {
    if (i)
      out += ", ";
    auto &row = j.items[i];
    out += "(" + python_repr(row.items[0].text) + ", [";
    auto &names = row.items[1].items;
    for (size_t k = 0; k < names.size(); ++k) {
      if (k)
        out += ", ";
      out += python_repr(names[k].text);
    }
    out += "])";
  }
  return out + "]";
}
} // namespace
bool arrays_equal(const umr::Array &a, const umr::Array &b, bool equal_nan) {
  if (a.shape != b.shape)
    return false;
  auto x = umr::contiguous_array(a), y = umr::contiguous_array(b);
  size_t count = x.nbytes / x.itemsize;
  if (numeric(x) && numeric(y)) {
    for (size_t i = 0; i < count; ++i) {
      auto u = scalar(x, i), v = scalar(y, i);
      // NumPy promotes integer/float operands before comparing.
      if (kind(x) == 'f' || kind(y) == 'f') {
        u = double(u);
        v = double(v);
      }
      if (u != v && !(equal_nan && std::isnan(u) && std::isnan(v)))
        return false;
    }
    return true;
  }
  if ((kind(x) == 'U' || kind(x) == 'S') && kind(y) == kind(x)) {
    for (size_t i = 0; i < count; ++i)
      if (string_item(x, i) != string_item(y, i))
        return false;
    return true;
  }
  return x.dtype == y.dtype && x.nbytes == y.nbytes &&
         (!x.nbytes || std::memcmp(x.data, y.data, x.nbytes) == 0);
}
Comparison compare_directories(const fs::path &a, const fs::path &b,
                               const fs::path &cache,
                               const std::optional<fs::path> &run) {
  auto ta = read_json(a / "timings.json"), tb = read_json(b / "timings.json");
  need(ta.kind == J::Kind::Object && tb.kind == J::Kind::Object,
       "timings must be objects");
  Comparison result;
  J abdiff = J::object(), cachediff = J::object(), rundiff = J::object();
  std::vector<std::string> labels;
  for (auto &[k, v] : ta.entries)
    if (tb.find(k))
      labels.push_back(k);
  std::sort(labels.begin(), labels.end());
  result.clips = labels.size();
  for (auto &lab : labels) {
    auto za = umr::load_cache(a / (lab + ".npz")),
         zb = umr::load_cache(b / (lab + ".npz"));
    std::set<std::string> keys;
    for (auto &[k, v] : za)
      keys.insert(k);
    for (auto &[k, v] : zb)
      keys.insert(k);
    keys.erase("anchors_meta");
    std::vector<std::string> diff;
    for (auto &k : keys) {
      auto x = find(za, k), y = find(zb, k);
      if (!x || !y || !arrays_equal(*x, *y, kind(*x) == 'f')) {
        diff.push_back(k);
        if (x && y)
          note(abdiff, k, *x, *y);
      }
    }
    mismatch(result.bad_ab, lab, diff);
    std::vector<fs::path> hits;
    if (fs::is_directory(cache))
      for (auto &p : fs::directory_iterator(cache)) {
        auto name = p.path().filename().string();
        if (p.is_regular_file() && name.starts_with(lab + "_") &&
            name.ends_with(".npz"))
          hits.push_back(p.path());
      }
    std::sort(hits.begin(), hits.end());
    std::optional<umr::Cache> zr;
    if (run && fs::is_regular_file(*run / (lab + ".npz")))
      zr = umr::load_cache(*run / (lab + ".npz"));
    if (zr)
      if (auto active = find(*zr, "anchors_active")) {
        std::vector<fs::path> same;
        for (auto &h : hits) {
          auto z = umr::load_cache(h);
          auto act = find(z, "anchors_active");
          if (act && act->shape == active->shape &&
              arrays_equal(field(z, "anchors_c"), field(*zr, "anchors_c")))
            same.push_back(h);
        }
        if (!same.empty())
          hits = std::move(same);
      }
    if (!hits.empty()) {
      ++result.cache_clips;
      auto z = umr::load_cache(hits.back());
      diff.clear();
      std::vector<std::string> missing;
      for (auto &[k, y] : zb)
        if (k.starts_with("anchors_") && k != "anchors_meta") {
          auto x = find(z, k);
          if (!x)
            missing.push_back(k);
          else if (!arrays_equal(*x, y)) {
            diff.push_back(k);
            note(cachediff, k, *x, y);
          }
        }
      diff.insert(diff.end(), missing.begin(), missing.end());
      mismatch(result.bad_cache, lab, diff);
    }
    bool metrics = std::any_of(zb.begin(), zb.end(), [](auto &v) {
      return v.first.starts_with("metrics_");
    });
    if (zr && metrics) {
      ++result.run_clips;
      diff.clear();
      // The original deliberately compares only metrics present in the run.
      for (auto &[k, y] : zb)
        if (k.starts_with("metrics_"))
          if (auto x = find(*zr, k))
            if (!arrays_equal(*x, y, kind(*x) == 'f')) {
              diff.push_back(k);
              note(rundiff, k, *x, y);
            }
      mismatch(result.bad_run, lab, diff);
    }
  }
  result.maxdiff.set("ab", abdiff);
  result.maxdiff.set("cache", cachediff);
  result.maxdiff.set("run", rundiff);
  auto total = [&](const J &t, const std::string &key,
                   const std::string &method = "") {
    double sum = 0;
    for (auto &lab : labels) {
      auto &v = member(member(t, lab), key);
      if (method.empty())
        sum += number(v);
      else if (auto p = v.find(method))
        sum += number(*p);
    }
    return sum;
  };
  auto worst = [&](const J &t) {
    double out = 0;
    for (auto &lab : labels) {
      auto &v = member(t, lab);
      double frames = number(member(v, "frames"));
      need(frames > 0, "timing frames must be positive");
      out = std::max(out, 1000 * number(member(v, "extract_s")) / frames);
    }
    return out;
  };
  std::set<std::string> methods;
  for (auto &lab : labels) {
    double frames = number(member(member(ta, lab), "frames"));
    need(std::isfinite(frames) && frames >= 0 && frames == std::floor(frames),
         "invalid timing frames");
    result.frames += size_t(frames);
    for (auto &[m, v] : member(member(ta, lab), "score_s").entries)
      methods.insert(m);
  }
  std::ostringstream s;
  s << result.clips << " clips, " << result.frames << " frames\n";
  s << "| | " << a.filename().string() << " | " << b.filename().string()
    << " | speed-up |\n|---|---:|---:|---:|\n";
  double ea = total(ta, "extract_s"), eb = total(tb, "extract_s");
  s << std::fixed << std::setprecision(0) << "| extraction total (s) | " << ea
    << " | " << eb << " | " << std::setprecision(1) << (eb ? ea / eb : 0)
    << "x |\n";
  s << std::setprecision(0) << "| extraction worst clip (ms/frame) | "
    << worst(ta) << " | " << worst(tb) << " | |\n";
  for (auto &m : methods) {
    double sa = total(ta, "score_s", m), sb = total(tb, "score_s", m);
    s << std::setprecision(0) << "| scoring " << m << " (s) | " << sa << " | "
      << sb << " | " << std::setprecision(1) << sa / std::max(sb, 1e-9)
      << "x |\n";
  }
  s << std::setprecision(0) << "| loading (s) | " << total(ta, "load_s")
    << " | " << total(tb, "load_s") << " | |\n\n";
  s << a.filename().string() << " vs " << b.filename().string() << ": "
    << result.clips - result.bad_ab.items.size() << '/' << result.clips
    << " clips identical " << first_five(result.bad_ab) << '\n';
  s << b.filename().string() << " anchors vs anchor cache: "
    << result.cache_clips - result.bad_cache.items.size() << '/'
    << result.cache_clips << " identical " << first_five(result.bad_cache)
    << '\n';
  if (run)
    s << b.filename().string() << " metrics vs stored run: "
      << result.run_clips - result.bad_run.items.size() << '/'
      << result.run_clips << " identical " << first_five(result.bad_run)
      << '\n';
  s << "max |diff| of the differing arrays: "
    << dexterous::bench_json(result.maxdiff) << '\n';
  result.report = s.str();
  return result;
}
} // namespace htmr::emr::certified

namespace htmr::emr::certified {
namespace {
std::string normalized(const char *p) {
  std::string s = p ? p : "";
  auto first = s.find_first_not_of(" \t\r\n"),
       last = s.find_last_not_of(" \t\r\n");
  s = first == std::string::npos ? "" : s.substr(first, last - first + 1);
  for (auto &c : s)
    c = char(std::tolower(static_cast<unsigned char>(c)));
  return s;
}
void valid_mesh(const HandMesh &m, bool nonempty = true) {
  need(!nonempty || (!m.vertices.empty() && !m.faces.empty()),
       "empty geometry");
  for (auto &p : m.vertices)
    need(p.allFinite(), "nonfinite vertex");
  for (auto &f : m.faces)
    for (int i = 0; i < 3; ++i)
      need(f[i] >= 0 && size_t(f[i]) < m.vertices.size(),
           "face index out of bounds");
}
void valid_points(const HandPoints &p) {
  for (auto &v : p)
    need(v.allFinite(), "nonfinite query point");
}
std::pair<V, V> mesh_box(const HandMesh &m) {
  if (m.faces.empty())
    return {V::Zero(), V::Zero()};
  V lo = m.vertices[m.faces[0][0]], hi = lo;
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j) {
      lo = lo.cwiseMin(m.vertices[f[j]]);
      hi = hi.cwiseMax(m.vertices[f[j]]);
    }
  return {lo, hi};
}
std::vector<double> flat(const HandPoints &p) {
  std::vector<double> v;
  v.reserve(p.size() * 3);
  for (auto &x : p)
    for (int j = 0; j < 3; ++j)
      v.push_back(x[j]);
  return v;
}
HandPoints read_points(const umr::Array &a) {
  need(a.shape.size() == 2 && a.shape[1] == 3, "expected [N,3] points");
  auto v = doubles(a);
  HandPoints p;
  for (size_t i = 0; i < v.size(); i += 3)
    p.emplace_back(v[i], v[i + 1], v[i + 2]);
  valid_points(p);
  return p;
}
V read_origin(const umr::Cache &c) {
  auto &a = field(c, "origin");
  need(a.shape == std::vector<size_t>{3}, "invalid origin shape");
  auto v = doubles(a);
  V p(v[0], v[1], v[2]);
  need(p.allFinite(), "nonfinite origin");
  return p;
}
double read_scalar(const umr::Cache &c, const std::string &k) {
  auto &a = field(c, k);
  need(a.shape.empty(), "expected scalar " + k);
  return doubles(a).at(0);
}
size_t grid_size(const Eigen::Vector3i &s) {
  size_t n = 1;
  for (int j = 0; j < 3; ++j) {
    need(s[j] > 0 && size_t(s[j]) <= size_t(1 << 26) / n,
         "geometry grid exceeds resource limit");
    n *= s[j];
  }
  return n;
}
size_t offset(const Eigen::Vector3i &i, const Eigen::Vector3i &s) {
  return (size_t(i.x()) * s.y() + i.y()) * s.z() + i.z();
}
Eigen::Vector3i coordinate(size_t n, const Eigen::Vector3i &s) {
  int z = n % s.z();
  n /= s.z();
  int y = n % s.y();
  return {int(n / s.y()), y, z};
}
Eigen::Vector3i grid_shape(const umr::Array &a) {
  need(a.shape.size() == 3, "expected 3D grid");
  Eigen::Vector3i s;
  for (int j = 0; j < 3; ++j) {
    need(a.shape[j] > 0 && a.shape[j] <= INT_MAX, "invalid grid shape");
    s[j] = int(a.shape[j]);
  }
  grid_size(s);
  return s;
}
// Shared caches use content keys, not dangling raw mesh pointers. Keep a
// bounded number alive; equal separately-loaded robot links share the same
// structure.
template <class T> struct Memo {
  std::mutex mutex;
  std::map<std::string, std::shared_ptr<const T>> values;
};
template <class T, class F>
std::shared_ptr<const T> memo(Memo<T> &cache, const std::string &key, F build) {
  {
    std::lock_guard lock(cache.mutex);
    if (auto it = cache.values.find(key); it != cache.values.end())
      return it->second;
  }
  auto value = std::make_shared<const T>(build());
  std::lock_guard lock(cache.mutex);
  if (cache.values.size() >= 8)
    cache.values.erase(cache.values.begin());
  return cache.values.emplace(key, value).first->second;
}
std::string precise(double v) {
  std::ostringstream s;
  s << std::setprecision(17) << v;
  return s.str();
}
} // namespace
bool certified_enabled() {
  auto p = std::getenv("EMR_CERTIFIED_GEOMETRY");
  if (!p)
    return true;
  auto s = normalized(p);
  return s != "0" && s != "off" && s != "false" && s != "no";
}
std::optional<fs::path> geometry_cache_dir() {
  if (auto p = std::getenv("EMR_GEOMETRY_CACHE")) {
    auto s = normalized(p);
    if (s.empty() || s == "0" || s == "off" || s == "none" || s == "false")
      return {};
    return fs::path(p);
  }
  return emr_roots(repository()).cache / "geometry";
}
std::string geometry_key(const HandMesh &m, const std::string &parameters) {
  valid_mesh(m, false);
  EVP_MD_CTX *raw = EVP_MD_CTX_new();
  need(raw, "SHA1 allocation failed");
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(raw,
                                                              EVP_MD_CTX_free);
  need(EVP_DigestInit_ex(ctx.get(), EVP_sha1(), nullptr) == 1,
       "SHA1 initialization failed");
  auto update = [&](const void *p, size_t n) {
    need(EVP_DigestUpdate(ctx.get(), p, n) == 1, "SHA1 update failed");
  };
  // Explicit little endian wire representation, independent of struct padding.
  auto word = [&](uint64_t u) {
    unsigned char b[8];
    for (int i = 0; i < 8; ++i)
      b[i] = static_cast<unsigned char>(u >> (8 * i));
    update(b, 8);
  };
  const std::string tag = "htmr-certified-v2-native-grid-v1";
  update(tag.data(), tag.size());
  word(m.vertices.size());
  for (auto &p : m.vertices)
    for (int j = 0; j < 3; ++j)
      word(std::bit_cast<uint64_t>(p[j]));
  word(m.faces.size());
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j)
      word(uint64_t(f[j]));
  update(parameters.data(), parameters.size());
  unsigned char bytes[EVP_MAX_MD_SIZE];
  unsigned n = 0;
  need(EVP_DigestFinal_ex(ctx.get(), bytes, &n) == 1,
       "SHA1 finalization failed");
  std::ostringstream s;
  for (size_t i = 0; i < 12; ++i)
    s << std::hex << std::setw(2) << std::setfill('0') << int(bytes[i]);
  return s.str();
}
std::optional<umr::Cache> load_cached(const std::string &kind,
                                      const std::string &key, size_t faces) {
  if (faces < DISK_MIN_FACES)
    return {};
  auto base = geometry_cache_dir();
  if (!base)
    return {};
  try {
    auto p = *base / (kind + "_" + key + ".npz");
    if (fs::is_regular_file(p))
      return umr::load_cache(p);
  } catch (const std::exception &) {
  }
  return {};
}
void save_cached(const std::string &kind, const std::string &key, size_t faces,
                 const umr::Cache &arrays) {
  if (faces < DISK_MIN_FACES)
    return;
  auto base = geometry_cache_dir();
  if (!base)
    return;
  try {
    fs::create_directories(*base);
    write_npz(*base / (kind + "_" + key + ".npz"), arrays);
  } catch (const std::exception &) {
  } // cache is best effort
}
struct SurfaceBounds::Index {
  std::vector<umr::Vec3> points;
  std::unique_ptr<umr::KDTree> tree;
  explicit Index(const HandPoints &p) {
    for (auto &v : p)
      points.push_back({v.x(), v.y(), v.z()});
    tree = std::make_unique<umr::KDTree>(points);
  }
};
void SurfaceBounds::index() {
  need(!samples.empty() && std::isfinite(cover) && cover >= 0 &&
           std::isfinite(slack) && slack >= 0,
       "invalid surface bounds");
  valid_points(samples);
  index_ = std::make_shared<Index>(samples);
}
SurfaceBounds SurfaceBounds::build(const HandMesh &m, double edge) {
  valid_mesh(m);
  need(std::isfinite(edge) && edge > 0, "invalid sample edge");
  // Longest-edge bisection bounds memory for long slivers. Every leaf triangle
  // has max edge <= edge, so cover=max_edge/sqrt(3) is conservative.
  struct Triangle {
    V a, b, c;
    int depth;
  };
  std::vector<Triangle> todo;
  HandPoints exact;
  double longest = 0;
  for (auto &f : m.faces) {
    todo.push_back({m.vertices[f[0]], m.vertices[f[1]], m.vertices[f[2]], 0});
    while (!todo.empty()) {
      auto t = todo.back();
      todo.pop_back();
      std::array<V, 3> p{t.a, t.b, t.c};
      double lens[3] = {(p[1] - p[0]).norm(), (p[2] - p[1]).norm(),
                        (p[0] - p[2]).norm()};
      int k = int(std::max_element(lens, lens + 3) - lens);
      if (lens[k] <= edge) {
        longest = std::max(longest, lens[k]);
        exact.insert(exact.end(), p.begin(), p.end());
        need(exact.size() <= size_t(1 << 26),
             "surface subdivision exceeds resource limit");
      } else {
        need(t.depth < 128, "surface subdivision did not converge");
        int j = (k + 1) % 3, l = (k + 2) % 3;
        V mid = (p[k] + p[j]) * .5;
        todo.push_back({p[k], mid, p[l], t.depth + 1});
        todo.push_back({mid, p[j], p[l], t.depth + 1});
      }
    }
  }
  auto less = [](const V &a, const V &b) {
    for (int j = 0; j < 3; ++j) {
      if (a[j] < b[j])
        return true;
      if (a[j] > b[j])
        return false;
    }
    return false;
  };
  std::sort(exact.begin(), exact.end(), less);
  exact.erase(std::unique(exact.begin(), exact.end(),
                          [](const V &a, const V &b) { return a == b; }),
              exact.end());
  SurfaceBounds out;
  out.cover = longest / std::sqrt(3.);
  out.origin_ = exact[0];
  for (auto &p : exact)
    out.origin_ = out.origin_.cwiseMin(p);
  out.samples.reserve(exact.size());
  for (auto &p : exact) {
    V q = out.origin_ + (p - out.origin_).cast<float>().cast<double>();
    out.slack = std::max(out.slack, (q - p).norm());
    out.samples.push_back(q);
  }
  out.slack *= 1. + 1e-6;
  out.index();
  return out;
}
DistanceBounds SurfaceBounds::bounds(const HandPoints &p,
                                     std::optional<double> reach) const {
  need(bool(index_), "uninitialized surface bounds");
  valid_points(p);
  if (reach)
    need(std::isfinite(*reach) && *reach >= 0, "invalid reach");
  DistanceBounds out;
  if (p.empty())
    return out;
  std::vector<umr::Vec3> q;
  for (auto &v : p)
    q.push_back({v.x(), v.y(), v.z()});
  auto ids = index_->tree->query(q, 1);
  for (size_t i = 0; i < p.size(); ++i) {
    double d = (p[i] - samples.at(ids[i])).norm();
    bool far = reach && d >= *reach;
    out.lower.push_back(
        std::max(0., (far ? *reach : d) - cover - slack - DIST_TOL));
    out.upper.push_back(far ? INFINITY : d + slack + DIST_TOL);
  }
  return out;
}
umr::Cache SurfaceBounds::to_npz_dict() const {
  std::vector<float> v;
  for (auto &p : samples)
    for (int j = 0; j < 3; ++j)
      v.push_back(float(p[j] - origin_[j]));
  return {{"origin", real_array({origin_.x(), origin_.y(), origin_.z()}, {3})},
          {"offsets", array(v, {samples.size(), 3}, "<f4")},
          {"cover", real_array({cover}, {})},
          {"slack", real_array({slack}, {})}};
}
SurfaceBounds SurfaceBounds::from_npz_dict(const umr::Cache &c) {
  SurfaceBounds out;
  out.origin_ = read_origin(c);
  out.samples = read_points(field(c, "offsets"));
  for (auto &p : out.samples)
    p += out.origin_;
  out.cover = read_scalar(c, "cover");
  out.slack = read_scalar(c, "slack");
  out.index();
  return out;
}
std::shared_ptr<const SurfaceBounds> surface_bounds(const HandMesh &m,
                                                    double edge) {
  static Memo<SurfaceBounds> cache;
  auto key = geometry_key(m, "surface_bounds:" + precise(edge));
  return memo(cache, key, [&]() {
    if (auto c = load_cached("surface_bounds", key, m.faces.size()))
      try {
        return SurfaceBounds::from_npz_dict(*c);
      } catch (const std::exception &) {
      }
    auto out = SurfaceBounds::build(m, edge);
    save_cached("surface_bounds", key, m.faces.size(), out.to_npz_dict());
    return out;
  });
}
std::vector<double> winding_number(const HandPoints &p, const HandMesh &m) {
  valid_mesh(m, false);
  valid_points(p);
  std::vector<double> out;
  out.reserve(p.size());
  for (auto &q : p) {
    double sum = 0, correction = 0;
    for (auto &f : m.faces) {
      V a = m.vertices[f[0]] - q, b = m.vertices[f[1]] - q,
        c = m.vertices[f[2]] - q;
      double la = a.norm(), lb = b.norm(), lc = c.norm();
      double numerator = a.dot(b.cross(c)),
             denominator =
                 la * lb * lc + a.dot(b) * lc + a.dot(c) * lb + b.dot(c) * la;
      double angle = 2. * std::atan2(numerator, denominator);
      double y = angle - correction, t = sum + y;
      correction = (t - sum) - y;
      sum = t;
    }
    out.push_back(sum / (4. * std::numbers::pi));
  }
  return out;
}
WindingCap::WindingCap(const HandMesh &m) {
  valid_mesh(m, false);
  std::tie(lower, upper) = mesh_box(m);
  std::map<std::pair<int, int>, int64_t> edges;
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j) {
      int a = f[j], b = f[(j + 1) % 3];
      if (a != b)
        edges[std::minmax(a, b)] += a < b ? 1 : -1;
    }
  std::set<int> used;
  for (auto &[edge, net] : edges)
    if (net) {
      used.insert(edge.first);
      used.insert(edge.second);
      num_boundary_edges += size_t(std::abs(net));
    }
  if (used.empty())
    return;
  cap.vertices = m.vertices;
  V center = V::Zero();
  for (int i : used)
    center += m.vertices[i];
  center /= double(used.size());
  int id = int(cap.vertices.size());
  cap.vertices.push_back(center);
  for (auto &[edge, net] : edges)
    for (int64_t i = 0; i < std::abs(net); ++i)
      cap.faces.emplace_back(id, net > 0 ? edge.first : edge.second,
                             net > 0 ? edge.second : edge.first);
}
std::vector<bool> WindingCap::outside_box(const HandPoints &p) const {
  valid_points(p);
  std::vector<bool> out;
  for (auto &v : p)
    out.push_back((v.array() < lower.array()).any() ||
                  (v.array() > upper.array()).any());
  return out;
}
std::vector<int8_t> WindingCap::decide(const HandPoints &p) const {
  auto w = winding_number(p, cap);
  std::vector<int8_t> out;
  for (double v : w)
    out.push_back(!std::isfinite(v) || std::abs(v - .5) <= WIND_TOL ? -1
                  : v > .5                                          ? 1
                                                                    : 0);
  return out;
}
std::shared_ptr<const WindingCap> winding_cap(const HandMesh &m) {
  static Memo<WindingCap> cache;
  return memo(cache, geometry_key(m, "winding_cap"),
              [&]() { return WindingCap(m); });
}
namespace {
constexpr int64_t unknown = std::numeric_limits<int64_t>::min();
bool overlaps(const V &a, const V &b, const V &c, const V &d) {
  return (a.array() <= d.array()).all() && (c.array() <= b.array()).all();
}
// Separating-axis triangle/cube test. Padding only grows the surface band.
bool triangle_cube(const V &a, const V &b, const V &c, const V &center,
                   double half) {
  V p[3] = {a - center, b - center, c - center}, e[3] = {b - a, c - b, a - c};
  auto separated = [&](const V &axis) {
    double x = axis.dot(p[0]), y = axis.dot(p[1]), z = axis.dot(p[2]);
    double r = half * axis.cwiseAbs().sum();
    return std::min({x, y, z}) > r || std::max({x, y, z}) < -r;
  };
  for (int j = 0; j < 3; ++j)
    if (separated(V::Unit(j)))
      return false;
  if (separated(e[0].cross(e[1])))
    return false;
  for (auto &v : e)
    for (int j = 0; j < 3; ++j)
      if (separated(v.cross(V::Unit(j))))
        return false;
  return true;
}
struct TriangleTree {
  struct Triangle {
    V a, e1, e2, lo, hi;
  };
  struct Node {
    V lo, hi;
    int left = -1, right = -1;
    size_t begin = 0, end = 0;
  };
  std::vector<Triangle> tri;
  std::vector<size_t> order;
  std::vector<Node> nodes;
  explicit TriangleTree(const HandMesh &m) {
    for (auto &f : m.faces) {
      V a = m.vertices[f[0]], b = m.vertices[f[1]], c = m.vertices[f[2]];
      tri.push_back({a, b - a, c - a, a.cwiseMin(b).cwiseMin(c),
                     a.cwiseMax(b).cwiseMax(c)});
    }
    order.resize(tri.size());
    std::iota(order.begin(), order.end(), 0);
    if (!tri.empty())
      build(0, tri.size());
  }
  int build(size_t begin, size_t end) {
    int id = int(nodes.size());
    Node n;
    n.lo = tri[order[begin]].lo;
    n.hi = tri[order[begin]].hi;
    n.begin = begin;
    n.end = end;
    for (size_t i = begin + 1; i < end; ++i) {
      n.lo = n.lo.cwiseMin(tri[order[i]].lo);
      n.hi = n.hi.cwiseMax(tri[order[i]].hi);
    }
    nodes.push_back(n);
    if (end - begin > 16) {
      Eigen::Index axis;
      (n.hi - n.lo).maxCoeff(&axis);
      size_t mid = (begin + end) / 2;
      std::nth_element(order.begin() + begin, order.begin() + mid,
                       order.begin() + end, [&](size_t a, size_t b) {
                         return tri[a].lo[axis] + tri[a].hi[axis] <
                                tri[b].lo[axis] + tri[b].hi[axis];
                       });
      int left = build(begin, mid), right = build(mid, end);
      nodes[id].left = left;
      nodes[id].right = right;
    }
    return id;
  }
  void query(int id, const V &lo, const V &hi, std::vector<size_t> &out) const {
    auto &n = nodes[id];
    if (!overlaps(lo, hi, n.lo, n.hi))
      return;
    if (n.left < 0) {
      for (size_t i = n.begin; i < n.end; ++i)
        if (overlaps(lo, hi, tri[order[i]].lo, tri[order[i]].hi))
          out.push_back(order[i]);
    } else {
      query(n.left, lo, hi, out);
      query(n.right, lo, hi, out);
    }
  }
  std::pair<int, bool> crossings(const V &start, const V &end) const {
    if (nodes.empty())
      return {0, true};
    V pad = V::Constant(1e-9);
    std::vector<size_t> candidates;
    query(0, start.cwiseMin(end) - pad, start.cwiseMax(end) + pad, candidates);
    V d = end - start;
    int total = 0;
    constexpr double eps = 1e-6;
    for (auto id : candidates) {
      auto &t = tri[id];
      V pv = d.cross(t.e2);
      double det = t.e1.dot(pv), scale = d.norm() * t.e1.norm() * t.e2.norm();
      if (std::abs(det) <= eps * scale)
        return {0, false};
      V tv = start - t.a, qv = tv.cross(t.e1);
      double u = tv.dot(pv) / det, v = qv.dot(d) / det,
             time = t.e2.dot(qv) / det, w = 1 - u - v;
      bool miss =
          u < -eps || v < -eps || w < -eps || time < -eps || time > 1 + eps;
      bool hit = u > eps && v > eps && w > eps && time > eps && time < 1 - eps;
      if (!miss && !hit)
        return {0, false};
      if (hit)
        total += det > 0 ? 1 : -1;
    }
    return {total, true};
  }
};
} // namespace
struct ChainRegions::Index {
  TriangleTree tree;
  explicit Index(const HandMesh &m) : tree(m) {}
};
void ChainRegions::index() {
  valid_mesh(chain);
  need(origin.allFinite() && std::isfinite(pitch) && pitch > 0,
       "invalid chain grid");
  need(labels.size() == grid_size(shape) && !n.empty() && n[0] == unknown,
       "invalid chain labels");
  for (auto k : labels)
    need(k >= 0 && size_t(k) < n.size(), "invalid chain label index");
  index_ = std::make_shared<Index>(chain);
}
ChainRegions ChainRegions::build(const HandMesh &m, const WindingCap &cap) {
  valid_mesh(m);
  ChainRegions out;
  out.chain = m;
  if (!cap.cap.faces.empty()) {
    out.chain.vertices = cap.cap.vertices;
    for (auto f : cap.cap.faces) {
      std::swap(f[1], f[2]);
      out.chain.faces.push_back(f);
    }
  }
  auto [lo, hi] = mesh_box(out.chain);
  V extent = hi - lo;
  while (((extent / out.pitch).array().ceil() + 5).prod() > double(1 << 23))
    out.pitch *= 1.25;
  out.shape = ((extent / out.pitch).array().ceil() + 5).cast<int>();
  out.origin = lo - V::Constant(2 * out.pitch);
  size_t count = grid_size(out.shape);
  out.labels.assign(count, -1);
  double half = out.pitch * .5 + 1e-9 * out.pitch;
  for (auto &f : out.chain.faces) {
    V a = out.chain.vertices[f[0]], b = out.chain.vertices[f[1]],
      c = out.chain.vertices[f[2]];
    Eigen::Vector3i first =
        ((a.cwiseMin(b).cwiseMin(c) - out.origin) / out.pitch -
         V::Constant(.5 + 1e-9))
            .array()
            .ceil()
            .cast<int>()
            .matrix()
            .cwiseMax(Eigen::Vector3i::Zero());
    Eigen::Vector3i last =
        ((a.cwiseMax(b).cwiseMax(c) - out.origin) / out.pitch +
         V::Constant(.5 + 1e-9))
            .array()
            .floor()
            .cast<int>()
            .matrix()
            .cwiseMin(out.shape - Eigen::Vector3i::Ones());
    for (int x = first.x(); x <= last.x(); ++x)
      for (int y = first.y(); y <= last.y(); ++y)
        for (int z = first.z(); z <= last.z(); ++z) {
          Eigen::Vector3i ijk(x, y, z);
          auto id = offset(ijk, out.shape);
          if (out.labels[id] != 0 &&
              triangle_cube(a, b, c,
                            out.origin + out.pitch * ijk.cast<double>(), half))
            out.labels[id] = 0;
        }
  }
  out.n = {unknown};
  std::vector<size_t> queue;
  const Eigen::Vector3i offsets[6] = {{1, 0, 0},  {-1, 0, 0}, {0, 1, 0},
                                      {0, -1, 0}, {0, 0, 1},  {0, 0, -1}};
  for (size_t i = 0; i < count; ++i)
    if (out.labels[i] < 0) {
      int32_t lab = int32_t(out.n.size());
      queue.clear();
      queue.push_back(i);
      out.labels[i] = lab;
      for (size_t head = 0; head < queue.size(); ++head) {
        auto at = coordinate(queue[head], out.shape);
        for (auto &delta : offsets) {
          Eigen::Vector3i next = at + delta;
          if ((next.array() < 0).any() ||
              (next.array() >= out.shape.array()).any())
            continue;
          size_t id = offset(next, out.shape);
          if (out.labels[id] < 0) {
            out.labels[id] = lab;
            queue.push_back(id);
          }
        }
      }
      // Four spatially separated region samples must agree on an integer. A
      // conservative surface band ensures the whole connected component shares
      // it.
      HandPoints points;
      for (size_t j = 0; j < std::min<size_t>(4, queue.size()); ++j)
        points.push_back(
            out.origin +
            out.pitch *
                coordinate(queue[j * (queue.size() - 1) /
                                 std::max<size_t>(
                                     1, std::min<size_t>(4, queue.size()) - 1)],
                           out.shape)
                    .cast<double>());
      auto w = winding_number(points, m), wc = winding_number(points, cap.cap);
      int64_t value = unknown;
      for (size_t j = 0; j < w.size(); ++j) {
        double v = w[j] - wc[j], rounded = std::nearbyint(v);
        if (!std::isfinite(v) || std::abs(v - rounded) >= 1e-2 ||
            (j && int64_t(rounded) != value)) {
          value = unknown;
          break;
        }
        value = int64_t(rounded);
      }
      out.n.push_back(value);
    }
  out.index();
  return out;
}
std::vector<int8_t> ChainRegions::decide(const HandPoints &p,
                                         const WindingCap &cap) const {
  need(bool(index_), "uninitialized chain regions");
  valid_points(p);
  std::vector<int8_t> out(p.size(), -1);
  static const auto offsets = []() {
    std::vector<Eigen::Vector3i> v;
    for (int x = -3; x <= 3; ++x)
      for (int y = -3; y <= 3; ++y)
        for (int z = -3; z <= 3; ++z)
          v.emplace_back(x, y, z);
    std::stable_sort(v.begin(), v.end(), [](auto &a, auto &b) {
      return a.squaredNorm() < b.squaredNorm();
    });
    return v;
  }();
  auto known = [&](const Eigen::Vector3i &i) {
    if ((i.array() < 0).any() || (i.array() >= shape.array()).any())
      return unknown;
    return n.at(labels[offset(i, shape)]);
  };
  HandPoints have;
  std::vector<size_t> ids;
  std::vector<int64_t> integer;
  for (size_t k = 0; k < p.size(); ++k) {
    V rel = (p[k] - origin) / pitch;
    if ((rel.array().abs() > double(INT_MAX - 4)).any())
      continue;
    Eigen::Vector3i i;
    for (int j = 0; j < 3; ++j)
      i[j] = int(std::nearbyint(rel[j]));
    int64_t value = known(i);
    if (value == unknown)
      for (size_t j = 1; j < offsets.size(); ++j) {
        Eigen::Vector3i near = i + offsets[j];
        auto base = known(near);
        if (base == unknown)
          continue;
        auto [cross, ok] =
            index_->tree.crossings(origin + pitch * near.cast<double>(), p[k]);
        if (ok)
          value = base + cross;
        break;
      }
    if (value != unknown) {
      have.push_back(p[k]);
      ids.push_back(k);
      integer.push_back(value);
    }
  }
  auto w = winding_number(have, cap.cap);
  for (size_t j = 0; j < w.size(); ++j) {
    double value = w[j] + double(integer[j]);
    if (std::isfinite(value) && std::abs(value - .5) > WIND_TOL)
      out[ids[j]] = value > .5 ? 1 : 0;
  }
  return out;
}
umr::Cache ChainRegions::to_npz_dict() const {
  std::vector<int64_t> faces;
  for (auto &f : chain.faces)
    for (int j = 0; j < 3; ++j)
      faces.push_back(f[j]);
  return {
      {"origin", real_array({origin.x(), origin.y(), origin.z()}, {3})},
      {"pitch", real_array({pitch}, {})},
      {"labels",
       array(labels, {size_t(shape.x()), size_t(shape.y()), size_t(shape.z())},
             "<i4")},
      {"n", array(n, {n.size()}, "<i8")},
      {"chain_vertices",
       real_array(flat(chain.vertices), {chain.vertices.size(), 3})},
      {"chain_faces", array(faces, {chain.faces.size(), 3}, "<i8")}};
}
ChainRegions ChainRegions::from_npz_dict(const umr::Cache &c) {
  ChainRegions out;
  out.origin = read_origin(c);
  out.pitch = read_scalar(c, "pitch");
  auto &a = field(c, "labels");
  out.shape = grid_shape(a);
  auto labels = umr::contiguous_array(a);
  need(kind(labels) == 'i', "chain labels must be integers");
  for (size_t i = 0; i < labels.nbytes / labels.itemsize; ++i) {
    auto v = scalar(labels, i);
    need(v >= 0 && v <= INT32_MAX, "invalid chain label");
    out.labels.push_back(int32_t(v));
  }
  auto n = umr::contiguous_array(field(c, "n"));
  need(n.shape.size() == 1 && kind(n) == 'i', "invalid winding region array");
  for (size_t i = 0; i < n.nbytes / n.itemsize; ++i)
    out.n.push_back(int64_t(scalar(n, i)));
  out.chain.vertices = read_points(field(c, "chain_vertices"));
  auto &f = field(c, "chain_faces");
  need(f.shape.size() == 2 && f.shape[1] == 3 && kind(f) == 'i',
       "invalid chain faces");
  auto ff = doubles(f);
  for (size_t i = 0; i < ff.size(); i += 3) {
    Eigen::Vector3i face;
    for (int j = 0; j < 3; ++j) {
      need(ff[i + j] >= 0 && ff[i + j] < double(out.chain.vertices.size()),
           "invalid cached face");
      face[j] = int(ff[i + j]);
    }
    out.chain.faces.push_back(face);
  }
  out.index();
  return out;
}
std::shared_ptr<const ChainRegions> chain_regions(const HandMesh &m) {
  static Memo<ChainRegions> cache;
  auto key = geometry_key(m, "chain_regions");
  return memo(cache, key, [&]() {
    if (auto c = load_cached("chain_regions", key, m.faces.size()))
      try {
        return ChainRegions::from_npz_dict(*c);
      } catch (const std::exception &) {
      }
    auto out = ChainRegions::build(m, *winding_cap(m));
    save_cached("chain_regions", key, m.faces.size(), out.to_npz_dict());
    return out;
  });
}
std::vector<bool> exact_winding_inside(const HandPoints &p, const HandMesh &m) {
  valid_mesh(m, false);
  valid_points(p);
  if (p.empty() || m.faces.empty())
    return std::vector<bool>(p.size(), false);
  if (!certified_enabled())
    return hand_contact_winding(p, m);
  // Small meshes use exact sums until accumulated work amortizes a region grid.
  static std::mutex mutex;
  static std::map<std::string, uint64_t> spent;
  bool use = m.faces.size() >= 20000;
  auto key = geometry_key(m, "lazy");
  if (!use) {
    std::lock_guard lock(mutex);
    auto &n = spent[key];
    use = n >= 10000000;
    if (!use)
      n += uint64_t(p.size()) * m.faces.size();
    if (spent.size() > 128)
      spent.erase(spent.begin());
  }
  if (!use)
    return hand_contact_winding(p, m);
  auto cap = winding_cap(m);
  auto far = cap->outside_box(p);
  HandPoints outside, inside;
  std::vector<size_t> oi, ii;
  std::vector<int8_t> dec(p.size(), -1);
  for (size_t i = 0; i < p.size(); ++i)
    if (far[i]) {
      oi.push_back(i);
      outside.push_back(p[i]);
    }
  auto d = cap->decide(outside);
  for (size_t j = 0; j < d.size(); ++j)
    dec[oi[j]] = d[j];
  for (size_t i = 0; i < p.size(); ++i)
    if (dec[i] < 0) {
      ii.push_back(i);
      inside.push_back(p[i]);
    }
  if (!inside.empty()) {
    auto reg = chain_regions(m);
    d = reg->decide(inside, *cap);
    for (size_t j = 0; j < d.size(); ++j)
      dec[ii[j]] = d[j];
  }
  HandPoints todo;
  std::vector<size_t> ids;
  std::vector<bool> out(p.size());
  for (size_t i = 0; i < p.size(); ++i)
    if (dec[i] < 0) {
      todo.push_back(p[i]);
      ids.push_back(i);
    } else
      out[i] = dec[i] == 1;
  if (!todo.empty()) {
    auto exact = hand_contact_winding(todo, m);
    for (size_t j = 0; j < ids.size(); ++j)
      out[ids[j]] = exact[j];
  }
  return out;
}
UpperGrid UpperGrid::build(const UpperFunction &fn, const V &lo, const V &hi,
                           double h) {
  need(lo.allFinite() && hi.allFinite() && (hi.array() >= lo.array()).all() &&
           std::isfinite(h) && h > 0,
       "invalid upper grid box/pitch");
  UpperGrid out;
  out.origin = lo;
  out.pitch = h;
  V extent = ((hi - lo) / h).array().ceil();
  need((extent.array() < INT_MAX).all(), "upper grid shape overflow");
  out.shape = extent.cast<int>().cwiseMax(Eigen::Vector3i::Ones());
  size_t count = grid_size(out.shape);
  out.values.reserve(count);
  for (size_t start = 0; start < count; start += 4096) {
    size_t end = std::min(count, start + 4096);
    HandPoints p;
    for (size_t i = start; i < end; ++i)
      p.push_back(
          lo + h * (coordinate(i, out.shape).cast<double>() + V::Constant(.5)));
    auto values = fn(p);
    need(values.size() == p.size(), "upper callback returned wrong shape");
    for (double d : values) {
      need(!std::isnan(d) && d >= 0, "invalid upper distance");
      double v = d + h * std::sqrt(3.) / 2 + DIST_TOL;
      float f = float(v);
      if (double(f) < v)
        f = std::nextafter(f, INFINITY);
      out.values.push_back(f);
    }
  }
  return out;
}
std::vector<double> UpperGrid::operator()(const HandPoints &p) const {
  need(origin.allFinite() && std::isfinite(pitch) && pitch > 0 &&
           values.size() == grid_size(shape),
       "invalid upper grid");
  valid_points(p);
  std::vector<double> out(p.size(), INFINITY);
  const V upper = origin + pitch * shape.cast<double>();
  for (size_t k = 0; k < p.size(); ++k) {
    // Deliberate safety divergence from geometry/certified.py: checking a
    // floored index accepts a whole extra cell above the box. Such points have
    // no certified bound; return infinity so callers perform an exact query.
    if ((p[k].array() < origin.array()).any() ||
        (p[k].array() > upper.array()).any())
      continue;
    V rel = ((p[k] - origin) / pitch).array().floor();
    if ((rel.array() < 0).any() ||
        (rel.array() > shape.cast<double>().array()).any())
      continue;
    Eigen::Vector3i i = rel.cast<int>();
    for (int j = 0; j < 3; ++j)
      if (i[j] == shape[j])
        --i[j];
    out[k] = values[offset(i, shape)];
  }
  return out;
}
umr::Cache UpperGrid::to_npz_dict() const {
  return {
      {"origin", real_array({origin.x(), origin.y(), origin.z()}, {3})},
      {"pitch", real_array({pitch}, {})},
      {"values",
       array(values, {size_t(shape.x()), size_t(shape.y()), size_t(shape.z())},
             "<f4")}};
}
UpperGrid UpperGrid::from_npz_dict(const umr::Cache &c) {
  UpperGrid out;
  out.origin = read_origin(c);
  out.pitch = read_scalar(c, "pitch");
  out.shape = grid_shape(field(c, "values"));
  need(std::isfinite(out.pitch) && out.pitch > 0, "invalid grid pitch");
  for (double v : doubles(field(c, "values"))) {
    need(!std::isnan(v) && v >= 0, "invalid grid bound");
    out.values.push_back(float(v));
  }
  return out;
}
std::shared_ptr<const UpperGrid> upper_grid(const HandMesh &m,
                                            const UpperGrid::UpperFunction &fn,
                                            const std::string &extra) {
  static Memo<UpperGrid> cache;
  auto key = geometry_key(m, "upper_grid:0.002:" + extra);
  return memo(cache, key, [&]() {
    if (auto c = load_cached("upper_grid", key, m.faces.size()))
      try {
        return UpperGrid::from_npz_dict(*c);
      } catch (const std::exception &) {
      }
    auto [lo, hi] = mesh_box(m);
    auto out = UpperGrid::build(fn, lo, hi);
    save_cached("upper_grid", key, m.faces.size(), out.to_npz_dict());
    return out;
  });
}
} // namespace htmr::emr::certified

namespace htmr::emr::certified {
namespace {
// Exact fallback must not reenter a callback (notably winding -> winding).
struct ExactScope {
  const Accelerators *previous = active_accelerators;
  ExactScope() { active_accelerators = nullptr; }
  ~ExactScope() { active_accelerators = previous; }
};
V local_point(const Eigen::Matrix4d &P, const V &v) {
  V d = v - P.topRightCorner<3, 1>(), out;
  for (int j = 0; j < 3; ++j)
    out[j] = (P(0, j) * d[0] + P(1, j) * d[1]) + P(2, j) * d[2];
  return out;
}
bool watertight(const HandMesh &m) {
  std::map<std::pair<int, int>, size_t> edges;
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j)
      ++edges[std::minmax(f[j], f[(j + 1) % 3])];
  return !edges.empty() && std::all_of(edges.begin(), edges.end(),
                                       [](auto &kv) { return kv.second == 2; });
}
std::vector<bool> accelerated_inside(const HandPoints &p, const HandMesh &m) {
  // exact_winding_inside's undecided points call the primitive with hooks
  // suspended, so there is no recursive dispatch and no approximate answer.
  ExactScope exact;
  return exact_winding_inside(p, m);
}
Eigen::MatrixXd accelerated_weights(const std::vector<HandPoints> &vertices,
                                    const std::vector<HandObjectBody> &bodies,
                                    double threshold) {
  need(std::isfinite(threshold) && threshold >= 0 && !bodies.empty(),
       "invalid proximity inputs");
  size_t T = vertices.size(), N = T ? vertices[0].size() : 0;
  for (auto &frame : vertices) {
    need(frame.size() == N, "inconsistent vertex count");
    valid_points(frame);
  }
  Eigen::MatrixXd out = Eigen::MatrixXd::Zero(T, N);
  for (auto &body : bodies) {
    valid_mesh(body.mesh);
    need(body.poses.empty() || body.poses.size() == T,
         "object pose frame count");
    auto solid = hand_contact_solid_union(body.mesh);
    auto sb = surface_bounds(solid);
    auto [lo, hi] = mesh_box(body.mesh);
    double longest = 0;
    for (auto &f : solid.faces)
      for (int j = 0; j < 3; ++j)
        longest = std::max(
            longest,
            (solid.vertices[f[j]] - solid.vertices[f[(j + 1) % 3]]).norm());
    HandPoints near;
    std::vector<std::pair<size_t, size_t>> index;
    for (size_t t = 0; t < T; ++t) {
      if (!body.poses.empty())
        need(body.poses[t].allFinite(), "nonfinite body pose");
      for (size_t v = 0; v < N; ++v) {
        V p = body.poses.empty() ? vertices[t][v]
                                 : local_point(body.poses[t], vertices[t][v]);
        if ((p.array() >= lo.array() - threshold).all() &&
            (p.array() <= hi.array() + threshold).all()) {
          near.push_back(p);
          index.emplace_back(t, v);
        }
      }
    }
    if (near.empty())
      continue;
    auto bound = sb->bounds(near, threshold + sb->cover + 1e-6);
    std::vector<bool> hit(near.size());
    HandPoints undecided;
    std::vector<size_t> ids;
    for (size_t i = 0; i < near.size(); ++i) {
      // trimesh closest_point has merge/tie tolerances: a mathematical upper
      // distance alone cannot safely certify its threshold result.
      hit[i] = std::sqrt(std::pow(bound.upper[i] + longest, 2) + 1e-8) *
                   (1. + 1e-12) <=
               threshold;
      if (!hit[i] && bound.lower[i] <= threshold) {
        undecided.push_back(near[i]);
        ids.push_back(i);
      }
    }
    // Existing exact signed-distance primitive supplies ambiguous threshold
    // decisions. Limit each call below its unimplemented open-region threshold.
    size_t chunk = std::min<size_t>(
        4096, std::max<size_t>(1, ((size_t(1) << 26) - 1) /
                                      std::max<size_t>(1, solid.faces.size())));
    for (size_t start = 0; start < ids.size(); start += chunk) {
      size_t end = std::min(ids.size(), start + chunk);
      HandPoints part(undecided.begin() + start, undecided.begin() + end);
      ExactScope exact;
      auto values =
          hand_proximity_contact({part}, {{solid, {}, {}}}, threshold).weights;
      for (size_t j = start; j < end; ++j)
        hit[ids[j]] = values(0, j - start) != 0;
    }
    HandPoints remaining;
    std::vector<size_t> ri;
    for (size_t i = 0; i < hit.size(); ++i)
      if (!hit[i]) {
        remaining.push_back(near[i]);
        ri.push_back(i);
      }
    if (!remaining.empty()) {
      // Watertight extraction uses contact_sources' original ray semantics,
      // which differ from the metric sampler's Embree contains implementation.
      if (watertight(solid)) {
        for (size_t start = 0; start < ri.size(); start += 4096) {
          size_t end = std::min(ri.size(), start + 4096);
          HandPoints part(remaining.begin() + start, remaining.begin() + end);
          ExactScope exact;
          auto values =
              hand_proximity_contact({part}, {{solid, {}, {}}}, threshold)
                  .weights;
          for (size_t j = start; j < end; ++j)
            hit[ri[j]] = values(0, j - start) != 0;
        }
      } else {
        auto inside = accelerated_inside(remaining, solid);
        for (size_t j = 0; j < ri.size(); ++j)
          hit[ri[j]] = inside[j];
      }
    }
    for (size_t i = 0; i < hit.size(); ++i)
      if (hit[i])
        out(index[i].first, index[i].second) = 1.;
  }
  return out;
}
std::vector<double>
accelerated_penetration(const std::vector<HandPoints> &surface,
                        const HandObjectBody &body,
                        std::optional<uint64_t> seed) {
  need(body.poses.empty() || body.poses.size() == 1 ||
           body.poses.size() == surface.size(),
       "object pose frame count");
  auto mesh = hand_contact_solid_union(body.mesh);
  valid_mesh(mesh);
  V lo = V::Constant(INFINITY), hi = V::Constant(-INFINITY);
  for (auto &v : mesh.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  // The exact metric drops near-degenerate faces. Samples on a discarded
  // face cannot upper-bound distance to the retained triangle set.
  double area_limit = 1e-12 * (hi - lo).squaredNorm();
  for (auto &f : mesh.faces)
    if ((mesh.vertices[f[1]] - mesh.vertices[f[0]])
            .cross(mesh.vertices[f[2]] - mesh.vertices[f[0]])
            .norm() <= area_limit * (1. + 1e-10)) {
      ExactScope exact;
      return hand_metrics_penetration(surface, body, seed);
    }
  HandPoints points;
  std::vector<size_t> frames;
  for (size_t t = 0; t < surface.size(); ++t) {
    valid_points(surface[t]);
    Eigen::Matrix4d P = body.poses.empty()
                            ? Eigen::Matrix4d::Identity()
                            : body.poses[std::min(t, body.poses.size() - 1)];
    need(P.allFinite(), "nonfinite object pose");
    for (auto &v : surface[t]) {
      V p = local_point(P, v);
      if ((p.array() >= lo.array()).all() && (p.array() <= hi.array()).all()) {
        points.push_back(p);
        frames.push_back(t);
      }
    }
  }
  std::vector<double> result(surface.size());
  if (points.empty())
    return result;
  // Preserve the original watertight contains predicate and exact distances.
  // Open meshes reach our winding hook via hand_surface_mesh_inside.
  auto inside = hand_surface_mesh_inside(mesh, points, seed);
  HandPoints hit;
  std::vector<size_t> owners;
  for (size_t i = 0; i < points.size(); ++i)
    if (inside[i]) {
      hit.push_back(points[i]);
      owners.push_back(frames[i]);
    }
  if (hit.empty())
    return result;
  auto sb = surface_bounds(mesh);
  auto bounds = sb->bounds(hit);
  std::vector<std::vector<size_t>> by_frame(surface.size());
  for (size_t i = 0; i < hit.size(); ++i)
    by_frame[owners[i]].push_back(i);
  for (size_t t = 0; t < by_frame.size(); ++t) {
    auto &order = by_frame[t];
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return bounds.upper[a] > bounds.upper[b];
    });
    // Batch a few candidates per exact call, then discard only points whose
    // conservative upper distance cannot improve the running frame maximum.
    for (size_t start = 0; start < order.size();) {
      if (bounds.upper[order[start]] <= result[t])
        break;
      HandPoints batch;
      while (start < order.size() && batch.size() < 32) {
        auto id = order[start++];
        if (bounds.upper[id] > result[t])
          batch.push_back(hit[id]);
      }
      if (!batch.empty()) {
        auto distances = hand_metrics_mesh_distance(mesh, batch);
        for (double d : distances)
          result[t] = std::max(result[t], d);
      }
    }
  }
  return result;
}
const Accelerators hooks{accelerated_weights, accelerated_inside,
                         accelerated_penetration};
} // namespace
ScopedMode::ScopedMode(bool enabled) : previous_(active_accelerators) {
  active_accelerators = enabled ? &hooks : nullptr;
}
ScopedMode::~ScopedMode() { active_accelerators = previous_; }
} // namespace htmr::emr::certified
