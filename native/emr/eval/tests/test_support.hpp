#pragma once
// Validation-only utilities. No evaluator is used to calculate expected values.
#include "umr/array.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <regex>
#include <sched.h>
#include <set>
#include <signal.h>
#include <sstream>
#include <sys/file.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
namespace htmr::emr::eval_test {
using J = nlohmann::ordered_json;
inline void need(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
inline std::string bytes(const std::filesystem::path &p) {
  std::ifstream f(p, std::ios::binary);
  need(bool(f), "cannot read " + p.string());
  return {std::istreambuf_iterator<char>(f), {}};
}
inline void put(const std::filesystem::path &p, const std::string &s) {
  if (!p.parent_path().empty())
    std::filesystem::create_directories(p.parent_path());
  std::ofstream f(p, std::ios::binary);
  f << s;
  need(bool(f), "cannot write " + p.string());
}
inline J convert(const umr::Value &v) {
  using K = umr::Value::Kind;
  switch (v.kind) {
  case K::Null:
    return nullptr;
  case K::Bool:
    return v.boolean;
  case K::Integer:
    if (v.text[0] == '-')
      return std::stoll(v.text);
    else
      return std::stoull(v.text);
  case K::Float:
    return v.real;
  case K::String:
    return v.text;
  case K::Array: {
    J j = J::array();
    for (auto &x : v.items)
      j.push_back(convert(x));
    return j;
  }
  case K::Object: {
    J j = J::object();
    for (auto &[k, x] : v.entries)
      j[k] = convert(x);
    return j;
  }
  default:
    throw std::runtime_error("unexpected JSON binary");
  }
}
inline J read(const std::filesystem::path &p) { return convert(umr::parse_json(bytes(p))); }
inline void write(const std::filesystem::path &p, const J &j) { put(p, j.dump(2) + "\n"); }
inline std::string sha(const std::filesystem::path &p) {
  auto s = bytes(p);
  unsigned char out[EVP_MAX_MD_SIZE];
  unsigned n = 0;
  need(EVP_Digest(s.data(), s.size(), out, &n, EVP_sha256(), nullptr) == 1,
       "SHA256 failed");
  std::ostringstream o;
  for (unsigned i = 0; i < n; ++i)
    o << std::hex << std::setw(2) << std::setfill('0') << int(out[i]);
  return o.str();
}
inline std::set<std::string> files(const std::filesystem::path &p) {
  std::set<std::string> s;
  if (std::filesystem::exists(p))
    for (auto &e : std::filesystem::recursive_directory_iterator(p))
      if (e.is_regular_file())
        s.insert(e.path().lexically_relative(p).generic_string());
  return s;
}
inline J hashes(const std::filesystem::path &p, bool skip_eval = false) {
  J j = J::object();
  for (auto &s : files(p)) {
    bool skip = false;
    for (auto &part : std::filesystem::path(s))
      if (part == "eval")
        skip = true;
    if (!skip_eval || !skip)
      j[s] = sha(p / s);
  }
  return j;
}
inline void copy(const std::filesystem::path &a, const std::filesystem::path &b) {
  need(std::filesystem::exists(a), "missing frozen input " + a.string());
  if (std::filesystem::is_directory(a)) {
    std::filesystem::create_directories(b);
    std::filesystem::copy(a, b,
             std::filesystem::copy_options::recursive |
                 std::filesystem::copy_options::overwrite_existing);
  } else {
    std::filesystem::create_directories(b.parent_path());
    std::filesystem::copy_file(a, b, std::filesystem::copy_options::overwrite_existing);
  }
}
struct Temp {
  std::filesystem::path path;
  Temp() {
    std::string s =
        (std::filesystem::temp_directory_path() / "htmr-eval-test-XXXXXX").string();
    std::vector<char> b(s.begin(), s.end());
    b.push_back(0);
    auto *p = mkdtemp(b.data());
    need(p, "mkdtemp");
    path = p;
  }
  ~Temp() {
    std::error_code e;
    std::filesystem::remove_all(path, e);
  }
};
struct Lock {
  int fd = -1;
  explicit Lock(const std::filesystem::path &p) {
    std::filesystem::create_directories(p);
    fd = open((p / ".parity.lock").c_str(), O_CREAT | O_RDWR, 0600);
    if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB)) {
      if (fd >= 0)
        close(fd);
      throw std::runtime_error("parity workspace locked");
    }
  }
  ~Lock() {
    if (fd >= 0) {
      flock(fd, LOCK_UN);
      close(fd);
    }
  }
};
inline auto deadline = std::chrono::steady_clock::time_point::max();
inline int run(const std::vector<std::string> &args, const std::filesystem::path &cwd,
               const J &env, const std::filesystem::path &log, double timeout = 300) {
  need(!args.empty(), "empty command");
  std::filesystem::create_directories(log.parent_path());
  pid_t pid = fork();
  need(pid >= 0, "fork failed");
  if (pid == 0) {
    setpgid(0, 0);
    if (!cwd.empty() && chdir(cwd.c_str()))
      _exit(125);
    for (auto it = env.begin(); it != env.end(); ++it)
      setenv(it.key().c_str(), it.value().get<std::string>().c_str(), 1);
    int fd = open(log.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0600);
    if (fd < 0)
      _exit(125);
    dup2(fd, 1);
    dup2(fd, 2);
    close(fd);
    std::vector<char *> av;
    for (auto &s : args)
      av.push_back(const_cast<char *>(s.c_str()));
    av.push_back(nullptr);
    execv(av[0], av.data());
    _exit(127);
  }
  setpgid(pid, pid);
  auto end = std::min(
      deadline,
      std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<long long>(timeout * 1000)));
  int status = 0;
  for (;;) {
    auto r = waitpid(pid, &status, WNOHANG);
    if (r == pid)
      return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
    if (r < 0 && errno != EINTR) {
      kill(-pid, SIGKILL);
      waitpid(pid, &status, 0);
      throw std::runtime_error("waitpid failed");
    }
    if (std::chrono::steady_clock::now() >= end) {
      kill(-pid, SIGKILL);
      waitpid(pid, &status, 0);
      return 124;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}
inline long double num(const J &j) {
  need(j.is_number(), "expected number");
  if (j.is_number_unsigned())
    return j.get<uint64_t>();
  if (j.is_number_integer())
    return j.get<int64_t>();
  return j.get<double>();
}
struct Stats {
  size_t count = 0, finite = 0, exact = 0, finite_exact = 0, nonfinite_a = 0,
         nonfinite_b = 0, above = 0;
  long double sum = 0, max = 0;
  bool nan = true, posinf = true, neginf = true;
  void add(long double a, long double b) {
    ++count;
    nonfinite_a += !std::isfinite(a);
    nonfinite_b += !std::isfinite(b);
    nan &= std::isnan(a) == std::isnan(b);
    posinf &= (a == INFINITY) == (b == INFINITY);
    neginf &= (a == -INFINITY) == (b == -INFINITY);
    bool eq = a == b || (std::isnan(a) && std::isnan(b));
    exact += eq;
    if (std::isfinite(a) && std::isfinite(b)) {
      ++finite;
      finite_exact += eq;
      auto d = std::abs(a - b);
      sum += d;
      max = std::max(max, d);
      above += d > 1e-4L;
    }
  }
  void merge(const Stats &s) {
    count += s.count;
    finite += s.finite;
    exact += s.exact;
    finite_exact += s.finite_exact;
    nonfinite_a += s.nonfinite_a;
    nonfinite_b += s.nonfinite_b;
    above += s.above;
    sum += s.sum;
    max = std::max(max, s.max);
    nan &= s.nan;
    posinf &= s.posinf;
    neginf &= s.neginf;
  }
  J json() const {
    return J{{"numeric_count", count},
             {"finite_pair_count", finite},
             {"exact_count", exact},
             {"exact_ratio", count ? J(double(exact) / count) : J(nullptr)},
             {"finite_exact_count", finite_exact},
             {"finite_exact_ratio",
              finite ? J(double(finite_exact) / finite) : J(nullptr)},
             {"sum_abs_error", double(sum)},
             {"max_abs_error", finite ? J(double(max)) : J(nullptr)},
             {"mean_abs_error", finite ? J(double(sum / finite)) : J(nullptr)},
             {"above_tolerance_count", above},
             {"python_nonfinite_count", nonfinite_a},
             {"native_nonfinite_count", nonfinite_b},
             {"nan_mask_equal", nan},
             {"posinf_mask_equal", posinf},
             {"neginf_mask_equal", neginf}};
  }
};
inline void scalar(const J &a, const J &b, const std::string &p,
                   Stats *stats = nullptr) {
  if (a.is_number() && b.is_number()) {
    auto x = num(a), y = num(b);
    if (stats)
      stats->add(x, y);
    if (std::isnan(x) || std::isnan(y))
      need(std::isnan(x) && std::isnan(y), p + ": NaN mask");
    else if (std::isinf(x) || std::isinf(y))
      need(x == y, p + ": infinity mask");
    else
      need(std::abs(x - y) <= 1e-4L, p + ": numeric tolerance");
  } else
    need(a.type() == b.type() && a == b, p + ": scalar/type mismatch");
}
inline bool exact(const J &a, const J &b) {
  if (a.is_object()) {
    if (!b.is_object() || a.size() != b.size())
      return false;
    for (auto i = a.begin(); i != a.end(); ++i)
      if (!b.contains(i.key()) || !exact(i.value(), b[i.key()]))
        return false;
    return true;
  }
  if (a.is_array()) {
    if (!b.is_array() || a.size() != b.size())
      return false;
    for (size_t i = 0; i < a.size(); ++i)
      if (!exact(a[i], b[i]))
        return false;
    return true;
  }
  if (a.is_number() && b.is_number())
    return num(a) == num(b);
  return a.type() == b.type() && a == b;
}
inline bool gate(const std::string &k) {
  return k == "gates" || k == "gate_pass" || k == "pass" || k == "pass_r2" ||
         k == "pass_count" || k == "pass_r2_count" || k.rfind("gate:", 0) == 0;
}
inline void compare_json(const J &a, const J &b,
                         const std::vector<std::string> &dur = {},
                         bool gates = false, const std::string &p = "",
                         Stats *stats = nullptr, J *details = nullptr) {
  if (a.is_object()) {
    need(b.is_object() && a.size() == b.size(), p + ": object schema");
    for (auto i = a.begin(); i != a.end(); ++i) {
      need(b.contains(i.key()), p + ": missing key " + i.key());
      if (gates && gate(i.key()))
        need(exact(i.value(), b[i.key()]),
             p + ": exact gate verdict " + i.key());
      compare_json(i.value(), b[i.key()], dur, gates, p + "/" + i.key(), stats,
                   details);
    }
  } else if (a.is_array()) {
    need(b.is_array() && a.size() == b.size(), p + ": array shape");
    for (size_t i = 0; i < a.size(); ++i)
      compare_json(a[i], b[i], dur, gates, p + "/" + std::to_string(i), stats,
                   details);
  } else {
    for (auto &r : dur)
      if (std::regex_match(p, std::regex(r))) {
        for (auto *x : {&a, &b})
          need(x->is_number() && std::isfinite(num(*x)) && num(*x) >= 0,
               p + ": invalid duration");
        if (details)
          (*details)["excluded_durations"].push_back(
              J{{"path", p},
                {"python", a},
                {"native", b},
                {"reason", "fresh wall-clock measurement"}});
        return;
      }
    Stats local;
    scalar(a, b, p, &local);
    if (stats)
      stats->merge(local);
    if (details && local.count)
      (*details)["numeric_fields"][p] = local.json();
  }
}
inline const std::byte *element(const umr::Array &a, size_t i) {
  ptrdiff_t offset = 0;
  for (size_t axis = a.shape.size(); axis-- > 0;) {
    need(a.shape[axis] != 0, "index into empty array");
    offset += ptrdiff_t(i % a.shape[axis]) * a.strides[axis];
    i /= a.shape[axis];
  }
  return a.data + offset;
}
inline long double numeric(const umr::Array &a, size_t i) {
  const auto *p = element(a, i);
  char kind = a.dtype.size() > 1 ? a.dtype[1] : '?';
  bool big = a.dtype[0] == '>';
  unsigned char v[16] = {};
  need(a.itemsize <= 16, "numeric width");
  for (size_t k = 0; k < a.itemsize; ++k)
    v[k] = static_cast<unsigned char>(p[big ? a.itemsize - 1 - k : k]);
#define GET(T)                                                                 \
  {                                                                            \
    T x;                                                                       \
    std::memcpy(&x, v, sizeof x);                                              \
    return x;                                                                  \
  }
  if (kind == 'f') {
    if (a.itemsize == 8)
      GET(double);
    if (a.itemsize == 4)
      GET(float);
    if (a.itemsize == 2) {
      uint16_t h;
      memcpy(&h, v, 2);
      int e = (h >> 10) & 31;
      long double f = h & 1023;
      long double x = e == 31 ? (f ? NAN : INFINITY)
                      : e     ? std::ldexp(1 + f / 1024, e - 15)
                              : std::ldexp(f, -24);
      return h & 32768 ? -x : x;
    }
  }
  if (kind == 'i') {
    if (a.itemsize == 8)
      GET(int64_t);
    if (a.itemsize == 4)
      GET(int32_t);
    if (a.itemsize == 2)
      GET(int16_t);
    if (a.itemsize == 1)
      GET(int8_t);
  }
  if (kind == 'u' || kind == 'b') {
    if (a.itemsize == 8)
      GET(uint64_t);
    if (a.itemsize == 4)
      GET(uint32_t);
    if (a.itemsize == 2)
      GET(uint16_t);
    if (a.itemsize == 1)
      GET(uint8_t);
  }
#undef GET
  throw std::runtime_error("unsupported numeric dtype " + a.dtype);
}
inline J compare_npz(const std::filesystem::path &a, const std::filesystem::path &b,
                     Stats *total = nullptr) {
  auto x = umr::load_cache(a), y = umr::load_cache(b);
  std::map<std::string, umr::Array> yy(y.begin(), y.end());
  need(x.size() == y.size(), "NPZ keys");
  J report = J::object();
  for (auto &[k, raw] : x) {
    need(yy.count(k), "NPZ missing " + k);
    auto p = umr::contiguous_array(raw), q = umr::contiguous_array(yy.at(k));
    need(p.dtype == q.dtype, "NPZ dtype " + k);
    need(p.shape == q.shape, "NPZ shape " + k);
    need(p.nbytes == q.nbytes, "NPZ byte count " + k);
    Stats s;
    char kind = p.dtype.at(1);
    if (kind == 'f' || kind == 'i' || kind == 'u') {
      for (size_t i = 0; i < p.nbytes / p.itemsize; ++i) {
        auto u = numeric(p, i), v = numeric(q, i);
        s.add(u, v);
        if (kind != 'f')
          need(u == v, "NPZ integer values " + k);
      }
      need(s.nan && s.posinf && s.neginf && s.above == 0,
           "NPZ numeric/nonfinite " + k);
    } else {
      for (size_t i = 0; i < p.nbytes / p.itemsize; ++i)
        need(std::memcmp(element(p, i), element(q, i), p.itemsize) == 0,
             "NPZ non-floating values " + k);
    }
    report[k] = s.json();
    report[k]["python_shape"] = p.shape;
    report[k]["native_shape"] = q.shape;
    report[k]["dtype"] = p.dtype;
    if (total)
      total->merge(s);
  }
  return report;
}
struct Md {
  std::vector<std::string> spans, tokens;
  std::vector<long double> values;
};
inline Md split_md(const std::string &s) {
  static const std::regex r(
      R"([-+]?(?:(?:\d{1,3}(?:,\d{3})+|\d+)(?:\.\d*)?(?:[eE][+-]?\d+)?|\.\d+(?:[eE][+-]?\d+)?|nan|inf(?:inity)?))",
      std::regex::icase);
  Md m;
  size_t end = 0;
  auto word = [](unsigned char c) {
    return std::isalnum(c) || c == '_' || c == '.' || c >= 128;
  };
  for (std::sregex_iterator i(s.begin(), s.end(), r), e; i != e; ++i) {
    size_t p = i->position(), n = i->length();
    if ((p && word(s[p - 1])) || (p + n < s.size() && word(s[p + n])))
      continue;
    m.spans.push_back(s.substr(end, p - end));
    auto token = i->str();
    m.tokens.push_back(token);
    token.erase(std::remove(token.begin(), token.end(), ','), token.end());
    m.values.push_back(std::stold(token));
    end = p + n;
  }
  m.spans.push_back(s.substr(end));
  return m;
}
inline J compare_md(const std::filesystem::path &a, const std::filesystem::path &b,
                    Stats *total = nullptr) {
  auto sa = bytes(a), sb = bytes(b);
  auto x = split_md(sa), y = split_md(sb);
  need(x.spans == y.spans, "Markdown nonnumeric text/structure");
  need(x.values.size() == y.values.size(), "Markdown token count");
  Stats s;
  for (size_t i = 0; i < x.values.size(); ++i)
    s.add(x.values[i], y.values[i]);
  need(s.nan && s.posinf && s.neginf && s.above == 0,
       "Markdown numeric/nonfinite");
  if (total)
    total->merge(s);
  return J{{"within_tolerance", true},
           {"byte_exact", sa == sb},
           {"python_number_count", x.values.size()},
           {"statistics", s.json()}};
}
inline void compare_log(const std::filesystem::path &a, const std::filesystem::path &b) {
  auto stable = [](const std::filesystem::path &p) {
    std::istringstream f(bytes(p));
    std::string line, out;
    bool begun = false, verdict = false, diff = false;
    std::regex start(R"(\d+ clips, \d+ frames)"),
        duration(
            R"(^\| (extraction total \(s\)|extraction worst clip \(ms/frame\)|scoring .+ \(s\)|loading \(s\)) \|)");
    while (std::getline(f, line)) {
      if (std::regex_match(line, start))
        begun = true;
      if (!begun)
        continue;
      verdict |= line.find("clips identical") != std::string::npos;
      diff |= line.rfind("max |diff|", 0) == 0;
      if (!std::regex_search(line, duration))
        out += line + '\n';
    }
    need(begun && verdict && diff, "missing certified verdict/maxdiff");
    return out;
  };
  need(stable(a) == stable(b), "certified comparison output");
}
template <class F> void rejects(F fn) {
  bool caught = false;
  try {
    fn();
  } catch (const std::exception &) {
    caught = true;
  }
  need(caught, "deliberate mutation accepted");
}
inline umr::Array doubles(std::vector<double> v, std::vector<size_t> shape) {
  std::vector<std::byte> b(v.size() * 8);
  memcpy(b.data(), v.data(), b.size());
  return umr::make_array("<f8", shape, false, std::move(b));
}
inline void self_test(bool gates) {
  J a = {{"n", 3}, {"x", 1.}};
  compare_json(a, J{{"n", 3}, {"x", 1.00009}});
  for (auto b : std::vector<J>{
           J{{"n", 3}, {"x", 1.0002}}, J{{"n", 3}}, J{{"n", 3}, {"x", nullptr}},
           J{{"n", true}, {"x", 1.}}, J{{"n", 3}, {"x", NAN}}})
    rejects([&] { compare_json(a, b); });
  compare_json(J{{"eval_s", 1.}}, J{{"eval_s", 200.}}, {"/eval_s"});
  for (double v : {-1., double(NAN), double(INFINITY)})
    rejects([&] {
      compare_json(J{{"eval_s", 1.}}, J{{"eval_s", v}}, {"/eval_s"});
    });
  rejects([] {
    compare_json(J{{"solve_s", 1.}}, J{{"solve_s", 2.}}, {"/eval_s"});
  });
  rejects([] {
    compare_json(J{{"metrics", {{"eval_s", 1.}}}},
                 J{{"metrics", {{"eval_s", 1.001}}}}, {"/eval_s"});
  });
  rejects(
      [] { compare_json(J{{"metric", INFINITY}}, J{{"metric", -INFINITY}}); });
  rejects([] { compare_json(J{{"metric", NAN}}, J{{"metric", 0.}}); });
  Temp t;
  auto p = t.path / "a.npz", q = t.path / "b.npz";
  umr::save_cache(p, {{"x", doubles({1., NAN}, {2})}});
  umr::save_cache(q, {{"x", doubles({1.00009, NAN}, {2})}});
  compare_npz(p, q);
  for (auto x : {doubles({1.0002, NAN}, {2}), doubles({1., 0.}, {2}),
                 doubles({1., NAN}, {1, 2})}) {
    umr::save_cache(q, {{"x", x}});
    rejects([&] { compare_npz(p, q); });
  }
  std::vector<float> fv{1.f, NAN};
  std::vector<std::byte> fb(8);
  memcpy(fb.data(), fv.data(), 8);
  umr::save_cache(q,
                  {{"x", umr::make_array("<f4", {2}, false, std::move(fb))}});
  rejects([&] { compare_npz(p, q); });
  umr::save_cache(
      q, {{"x", doubles({1., NAN}, {2})}, {"unexpected", doubles({1.}, {})}});
  rejects([&] { compare_npz(p, q); });
  Stats s;
  for (auto pair : std::vector<std::pair<long double, long double>>{
           {1, 1}, {2, 2.00005}, {NAN, NAN}, {INFINITY, INFINITY}})
    s.add(pair.first, pair.second);
  need(s.count == 4 && s.finite == 2 && s.exact == 3 && s.nonfinite_a == 2 &&
           s.nan,
       "stats counts");
  need(std::abs(s.max - .00005L) < 1e-12 &&
           std::abs(s.sum / s.finite - .000025L) < 1e-12,
       "stats errors");
  need(s.json()["exact_ratio"] == .75, "stats ratio");
  Stats inf;
  inf.add(INFINITY, -INFINITY);
  need(!inf.posinf, "infinity stats");
  need(Stats{}.json()["exact_ratio"].is_null(), "empty ratio");
  Stats ints;
  ints.add(static_cast<long double>(1ULL << 60),
           static_cast<long double>((1ULL << 60) + 1));
  need(ints.max == 1, "integer precision");
  Stats detail;
  J diagnostics;
  compare_json(J{{"eval_s", 1.}, {"metric", {1., 2.}}},
               J{{"eval_s", 99.}, {"metric", {1., 2.00005}}}, {"/eval_s"},
               false, "", &detail, &diagnostics);
  need(detail.count == 2 && diagnostics["excluded_durations"].size() == 1 &&
           std::abs(detail.sum / detail.finite - .000025L) < 1e-12,
       "json details");
  Stats aggregate;
  aggregate.merge(s);
  aggregate.merge(s);
  need(aggregate.count == 8 && aggregate.json()["exact_ratio"] == .75 &&
           aggregate.max == s.max,
       "aggregate");
  p = t.path / "a.md";
  q = t.path / "b.md";
  put(p, "metric 3.0e-15 / 1.0; mask nan +inf -inf; count 1,000\n");
  put(q, "metric 3.3e-15 / 1.00009; mask nan +inf -inf; count 1,000\n");
  auto md = compare_md(p, q);
  need(md["within_tolerance"] == true && md["byte_exact"] == false &&
           md["python_number_count"] == 6 &&
           md["statistics"]["exact_ratio"] == 4. / 6,
       "markdown stats");
  for (auto text :
       {"metric 3.3e-15 / 1.0002; mask nan +inf -inf; count 1,000\n",
        "changed 3.3e-15 / 1.0; mask nan +inf -inf; count 1,000\n",
        "metric 3.3e-15 / 1.0; mask 0 +inf -inf; count 1,000\n",
        "metric 3.3e-15 / 1.0; mask nan -inf -inf; count 1,000\n",
        "metric 3.3e-15 / 1.0 2; mask nan +inf -inf; count 1,000\n",
        "metric 3.3e-15 / 1.0; mask nan +inf -inf; count 1,000  \n"}) {
    put(q, text);
    rejects([&] { compare_md(p, q); });
  }
  if (gates) {
    {
      Lock lock(t.path);
      rejects([&] { Lock other(t.path); });
    }
    {
      Lock lock(t.path);
    }
    compare_json(J{{"gates", {{"x", false}}}, {"pass", 0.}},
                 J{{"gates", {{"x", false}}}, {"pass", 0.}}, {}, true);
    for (auto k : {"gates", "gate_pass", "pass", "pass_r2", "pass_count",
                   "pass_r2_count", "gate:x"})
      rejects([&] { compare_json(J{{k, 0.}}, J{{k, 1e-8}}, {}, true); });
  }
  std::cout << "Comparator mutation tests passed\n";
}
} // namespace eval_test
