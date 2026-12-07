#include "emr/config/config.hpp"
#include "emr/config/registry.hpp"
#include "emr/human/motion.hpp"
#include "emr/io/result.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "locomotion.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
namespace htmr::emr {
namespace {
using eval::Json;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
Json from_value(const umr::Value &v);
Json read_json(const fs::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::runtime_error("cannot read " + p.string());
  return from_value(
      umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {})));
}
umr::Value value(const Json &j) {
  using V = umr::Value;
  if (j.is_null())
    return {};
  if (j.is_boolean())
    return V::logical(j.get<bool>());
  if (j.is_number_integer())
    return V::integer(j.dump());
  if (j.is_number())
    return V::floating(j.get<double>());
  if (j.is_string())
    return V::string(j.get<std::string>());
  auto v = j.is_array() ? V::array() : V::object();
  if (j.is_array())
    for (auto &x : j)
      v.items.push_back(value(x));
  else
    for (auto it = j.begin(); it != j.end(); ++it)
      v.set(it.key(), value(it.value()));
  return v;
}
Json from_value(const umr::Value &v) {
  using K = umr::Value::Kind;
  switch (v.kind) {
  case K::Null:
    return nullptr;
  case K::Bool:
    return v.boolean;
  case K::Integer:
    return Json::parse(v.text);
  case K::Float:
    return v.real;
  case K::String:
    return v.text;
  case K::Array: {
    auto j = Json::array();
    for (auto &x : v.items)
      j.push_back(from_value(x));
    return j;
  }
  case K::Object: {
    auto j = Json::object();
    for (auto &[k, x] : v.entries)
      j[k] = from_value(x);
    return j;
  }
  default:
    throw std::invalid_argument("binary value in evaluation metadata");
  }
}
const umr::Array &field(const umr::Cache &c, const std::string &k) {
  for (auto &[n, a] : c)
    if (n == k)
      return a;
  throw std::invalid_argument("missing result field: " + k);
}
double number(const umr::Array &a, size_t i) {
  if (a.itemsize == 0 || a.itemsize > 8 || a.dtype.size() < 2 ||
      i >= a.nbytes / a.itemsize)
    throw std::invalid_argument("invalid numeric result scalar");
  const auto *p = a.data + i * a.itemsize;
  bool swap = a.dtype[0] == '>';
  std::array<std::byte, 8> b{};
  std::memcpy(b.data(), p, a.itemsize);
  if (swap)
    std::reverse(b.begin(), b.begin() + a.itemsize);
  if (a.dtype[1] == 'f' && a.itemsize == 8) {
    double v;
    std::memcpy(&v, b.data(), 8);
    return v;
  }
  if (a.dtype[1] == 'f' && a.itemsize == 4) {
    float v;
    std::memcpy(&v, b.data(), 4);
    return v;
  }
  if (a.dtype[1] == 'i' && a.itemsize == 8) {
    int64_t v;
    std::memcpy(&v, b.data(), 8);
    return v;
  }
  if (a.dtype[1] == 'i' && a.itemsize == 4) {
    int32_t v;
    std::memcpy(&v, b.data(), 4);
    return v;
  }
  if (a.dtype[1] == 'u' && a.itemsize == 1) {
    uint8_t v;
    std::memcpy(&v, b.data(), 1);
    return v;
  }
  if (a.dtype[1] == 'u' && a.itemsize == 2) {
    uint16_t v;
    std::memcpy(&v, b.data(), 2);
    return v;
  }
  if (a.dtype[1] == 'u' && a.itemsize == 4) {
    uint32_t v;
    std::memcpy(&v, b.data(), 4);
    return v;
  }
  if (a.dtype[1] == 'u' && a.itemsize == 8) {
    uint64_t v;
    std::memcpy(&v, b.data(), 8);
    return v;
  }
  throw std::invalid_argument("unsupported result number dtype: " + a.dtype);
}
void relative(const Json &j) {
  if (j.is_string()) {
    auto s = j.get<std::string>();
    if (!s.empty() &&
        (s[0] == '/' || s[0] == '\\' ||
         (s.size() > 2 && s[1] == ':' && (s[2] == '/' || s[2] == '\\'))))
      throw std::invalid_argument(
          "shared result contains absolute provenance path");
  } else if (j.is_structured())
    for (auto &v : j)
      relative(v);
}
LocomotionResult load_any(const fs::path &p) {
  auto c = umr::load_cache(p);
  bool shared = false;
  for (auto &[k, a] : c)
    if (k == "format" && umr::unicode_scalar_text(a) == "emr_result_v1")
      shared = true;
  if (!shared)
    return LocomotionResult::load(p);
  LocomotionResult r;
  auto text = [&](const char *k) {
    return umr::unicode_scalar_text(field(c, k));
  };
  r.robot = text("robot");
  r.root_link = text("base_link");
  auto method = text("method"), source = text("reference"),
       root = text("reference_root");
  if (r.robot.empty() || r.root_link.empty() || method.empty() ||
      source.empty() || root.empty())
    throw std::invalid_argument("empty shared result identity");
  auto a = umr::contiguous_array(field(c, "qpos"));
  if (a.shape.size() != 2)
    throw std::invalid_argument("qpos must be a matrix");
  r.q.resize(a.shape[0], a.shape[1]);
  for (int t = 0; t < r.q.rows(); ++t)
    for (int j = 0; j < r.q.cols(); ++j)
      r.q(t, j) = number(a, t * r.q.cols() + j);
  auto &names = field(c, "joint_names");
  for (size_t i = 0; i < names.shape.at(0); ++i) {
    auto n = names;
    n.shape = {};
    n.strides = {};
    n.data += i * n.itemsize;
    n.nbytes = n.itemsize;
    r.joint_names.push_back(umr::unicode_scalar_text(n));
  }
  r.fps = number(field(c, "fps"), 0);
  int start = number(field(c, "reference_start"), 0);
  if (start < 0 || !(r.fps > 0) || r.q.rows() == 0 ||
      r.q.cols() != 7 + int(r.joint_names.size()) || !r.q.allFinite() ||
      std::set<std::string>(r.joint_names.begin(), r.joint_names.end())
              .size() != r.joint_names.size())
    throw std::invalid_argument("invalid shared result trajectory");
  for (int t = 0; t < r.q.rows(); ++t)
    if (std::abs(r.q.block(t, 3, 1, 4).norm() - 1) > 1e-3)
      throw std::invalid_argument("non-unit base quaternion");
  auto meta = from_value(umr::parse_json(text("meta_json")));
  relative(meta);
  relative(source);
  Json timing = Json::object();
  std::vector<std::string> erase;
  for (auto it = meta.begin(); it != meta.end(); ++it)
    if (it.key().ends_with("_s") && it.value().is_number()) {
      timing[it.key()] = it.value();
      erase.push_back(it.key());
    }
  for (auto &k : erase)
    meta.erase(k);
  meta["method"] = method;
  if (!meta.contains("fixed_joints"))
    meta["fixed_joints"] = Json::array();
  meta["dof"] = r.joint_names.size() - meta["fixed_joints"].size();
  meta["human_meta"] = {{"format", "auto"},
                        {"source", source},
                        {"source_root", root},
                        {"ground", "data"},
                        {"frames", {start, start + r.q.rows(), 1}}};
  r.meta = value(meta);
  r.timing = value(timing);
  return r;
}
std::string fixed(double x, int n) {
  std::ostringstream s;
  s << std::fixed << std::setprecision(n) << x;
  return s.str();
}
std::string grouped(double x) {
  std::string s = fixed(x, 0);
  for (int p = int(s.size()) - 3; p > 0; p -= 3)
    s.insert(p, ",");
  return s;
}
std::string markdown(const std::string &title, const Json &report) {
  std::ostringstream s;
  s << "# " << title
    << "\n\nReference: the human joints of each clip's source (SMPL-X or SOMA; "
       "benchmark definitions and thresholds). Means over clips; `*_max_*` and "
       "`max_step_deg` are maxima over clips, `step_events` a sum. Fractions "
       "are of frames (penetration, self-collision, limits) or foot-frames "
       "(floating, contact). Floor, sole and self-collision metrics use the "
       "evaluation geometry (true foot geometry, visual meshes of links "
       "without collision geometry); `bench_*` rows are the same metrics on "
       "the benchmark's collision geometry and sole points.\n\n| metric | ";
  bool first = true;
  for (auto it = report["runs"].begin(); it != report["runs"].end(); ++it) {
    if (!first)
      s << " | ";
    s << it.key();
    first = false;
  }
  s << " |\n|---|";
  for (auto &r : report["runs"]) {
    (void)r;
    s << "---:|";
  }
  s << '\n';
  for (auto &k : eval::summary_keys()) {
    s << "| " << k << " | ";
    first = true;
    for (auto &r : report["runs"]) {
      if (!first)
        s << " | ";
      s << eval::format_metric(r["summary"].value(k, Json(nullptr)), k);
      first = false;
    }
    s << " |\n";
  }
  s << "| solve fps | ";
  first = true;
  for (auto &r : report["runs"]) {
    if (!first)
      s << " | ";
    auto &t = r["timing"];
    s << (t["solve_fps"].is_number() ? grouped(t["solve_fps"]) : "n/a");
    if (t["solve_fps"].is_number() && t["devices"].is_number() &&
        t["devices"].get<int>())
      s << " (" << t["devices"].get<int>() << " dev)";
    first = false;
  }
  s << " |\n| clips / frames | ";
  first = true;
  for (auto &r : report["runs"]) {
    if (!first)
      s << " | ";
    s << r["clips"] << " / " << r["frames"];
    first = false;
  }
  s << " |\n\n## Per clip\n\n| run | clip | frames | limb deg | EE cm | foot "
       "pen >1/2/5 mm | worst foot mm | bench worst foot mm | body pen >1 mm | "
       "self-coll | bench self-coll | jerk RMS | jumps "
       "|\n|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|\n";
  for (auto &r : report["rows"]) {
    auto num = [&](const char *k, double scale = 1., int digits = 2) {
      return fixed(r[k].get<double>() * scale, digits);
    };
    s << "| " << r["run"].get<std::string>() << " | "
      << r["clip"].get<std::string>() << " | " << r["n_frames"] << " | "
      << num("limb_err_mean_deg") << " | " << num("ee_err_m", 100) << " | "
      << num("foot_pen_frac", 100) << " / " << num("foot_pen_frac_2mm", 100)
      << " / " << num("foot_pen_frac_5mm", 100, 3) << "% | "
      << num("foot_pen_max_m", 1000, 1) << " | "
      << num("bench_foot_pen_max_m", 1000, 1) << " | "
      << num("body_pen_frac", 100) << "% | " << num("self_coll_frac", 100)
      << "% | " << num("bench_self_coll_frac", 100) << "% | "
      << num("jjerk_rms", 1, 0) << " | " << r["step_events"] << " |\n";
  }
  return s.str();
}
} // namespace
int locomotion_eval_main(int argc, char **argv) {
  try {
    std::vector<std::string> runs, clips;
    bool filter = false;
    fs::path out, models, reference_dir;
    std::string title = "Locomotion retargeting evaluation";
    for (int i = 1; i < argc; ++i) {
      std::string k = argv[i], inline_value;
      auto eq = k.find('=');
      bool has_inline = eq != std::string::npos;
      if (has_inline) {
        inline_value = k.substr(eq + 1);
        k.resize(eq);
      }
      auto arg = [&]() {
        if (has_inline)
          return inline_value;
        if (i + 1 >= argc || std::string(argv[i + 1]).starts_with("--"))
          throw std::invalid_argument("missing value for " + k);
        return std::string(argv[++i]);
      };
      if (k == "--help" || k == "-h") {
        std::cout << "Usage: emr-native eval locomotion --run NAME=DIR [--run "
                     "NAME=DIR ...] --out DIR\n  --clips [STEM ...] "
                     "--body-models DIR --title TITLE --reference-dir DIR\n";
        return 0;
      }
      if (k == "--run")
        runs.push_back(arg());
      else if (k == "--out")
        out = arg();
      else if (k == "--body-models")
        models = arg();
      else if (k == "--reference-dir")
        reference_dir = arg();
      else if (k == "--title")
        title = arg();
      else if (k == "--clips") {
        filter = true;
        if (has_inline)
          clips.push_back(inline_value);
        while (i + 1 < argc && !std::string(argv[i + 1]).starts_with("--"))
          clips.push_back(argv[++i]);
      } else
        throw std::invalid_argument("unknown option: " + k);
    }
    if (runs.empty() || out.empty())
      throw std::invalid_argument("--run and --out are required");
    std::error_code ec;
    auto executable = fs::canonical("/proc/self/exe", ec);
    auto repo = environment_root(
        "HTMR_EMR_ROOT", cli_repository_root(executable, HTMR_EMR_SOURCE_ROOT),
        fs::current_path());
    auto roots = emr_roots(repo);
    auto output = [&](fs::path p) {
      return p.is_absolute() ? p : roots.outputs / p;
    };
    out = output(out);
    if (models.empty())
      models = environment_root("EMR_BODY_MODELS_DIR",
                                roots.data / "body_models", repo);
    fs::create_directories(out);
    Json report = {{"runs", Json::object()},
                   {"rows", Json::array()},
                   {"extra", Json::object()}};
    std::map<std::string, std::unique_ptr<eval::RobotModel>> robots;
    std::map<std::string, HumanMotion> humans;
    auto t0 = Clock::now();
    for (auto &spec : runs) {
      auto eq = spec.find('=');
      if (eq == spec.npos || eq == 0 || eq + 1 == spec.size())
        throw std::invalid_argument("--run must be NAME=DIR");
      auto name = spec.substr(0, eq);
      fs::path run = output(spec.substr(eq + 1));
      Json summary = fs::exists(run / "summary.json")
                         ? read_json(run / "summary.json")
                         : Json::object();
      std::vector<fs::path> files;
      for (auto &e : fs::directory_iterator(run))
        if (e.is_regular_file() && e.path().extension() == ".npz" &&
            (!filter || std::find(clips.begin(), clips.end(),
                                  e.path().stem().string()) != clips.end()))
          files.push_back(e.path());
      std::sort(files.begin(), files.end());
      Json rows = Json::array();
      double solve = 0;
      bool all_solve = true;
      size_t frames = 0;
      for (auto &f : files) {
        auto res = load_any(f);
        auto meta = from_value(res.meta), timing = from_value(res.timing);
        if (timing.contains("solve_s") && timing["solve_s"].is_number())
          solve += timing["solve_s"].get<double>();
        else
          all_solve = false;
        if (!robots.contains(res.robot))
          robots[res.robot] = std::make_unique<eval::RobotModel>(
              roots.config, roots.assets, res.robot);
        auto &robot = *robots.at(res.robot);
        eval::Matrix q(res.q.rows(), 7 + robot.joint_names.size());
        q.leftCols(7) = res.q.leftCols(7);
        for (size_t j = 0; j < robot.joint_names.size(); ++j) {
          auto it = std::find(res.joint_names.begin(), res.joint_names.end(),
                              robot.joint_names[j]);
          if (it == res.joint_names.end())
            throw std::invalid_argument("result missing joint: " +
                                        robot.joint_names[j]);
          q.col(j + 7) =
              res.q.col(7 + std::distance(res.joint_names.begin(), it));
        }
        std::vector<fs::path> candidates;
        if (meta.contains("config") && meta["config"].is_string())
          candidates.push_back(meta["config"].get<std::string>());
        candidates.push_back(run / "config.json");
        candidates.push_back("locomotion/smplx_to_" + res.robot + ".json");
        umr::Value cfg;
        for (auto &p : candidates) {
          auto path = p;
          if (!path.is_absolute() && !fs::exists(path))
            path = roots.config / path;
          if (fs::exists(path)) {
            cfg = load_locomotion_config(path, roots.config);
            break;
          }
        }
        if (cfg.kind == umr::Value::Kind::Null)
          throw std::invalid_argument("locomotion config not found");
        auto config = from_value(cfg);
        auto own = robot.limits;
        for (auto it = config["joint_limit_overrides"].begin();
             it != config["joint_limit_overrides"].end(); ++it) {
          auto j = std::find(robot.joint_names.begin(), robot.joint_names.end(),
                             it.key());
          if (j == robot.joint_names.end())
            throw std::invalid_argument("unknown limit override joint");
          own(j - robot.joint_names.begin(), 0) = it.value()[0];
          own(j - robot.joint_names.begin(), 1) = it.value()[1];
        }
        auto hm = meta.at("human_meta");
        std::string format = hm.value("format", "");
        if (reference_dir.empty() && format != "auto" &&
            format != "amass_npz" && format != "soma_npz")
          throw std::invalid_argument(
              "human source format " + format +
              " (AMASS-like SMPL-X or SOMA-X npz required)");
        std::string root = hm.value("source_root", "data");
        if (reference_dir.empty() && root != "data" && root != "repo")
          throw std::invalid_argument("unknown source root: " + root);
        fs::path source = hm.at("source").get<std::string>();
        if (!reference_dir.empty()) {
          source = reference_dir / (source.stem().string() + ".npz");
          root = "data";
        }
        source = root == "data" ? resolve_emr_data(roots, source.string())
                                : repo / source;
        if (!humans.contains(source.string()))
          humans[source.string()] =
              load_motion_npz(source, models, roots.data, repo);
        auto motion = humans.at(source.string());
        if (hm.contains("frames")) {
          auto a = hm["frames"];
          motion =
              motion.slice(a[0].is_null() ? 0 : a[0].get<int>(),
                           a[1].is_null() ? std::optional<int>{}
                                          : std::optional<int>{a[1].get<int>()},
                           a[2].is_null() ? 1 : a[2].get<int>());
        }
        auto [row, extra] =
            eval::evaluate_locomotion(robot, motion, q, res.fps, own);
        row["run"] = name;
        row["clip"] = f.stem().string();
        row["robot"] = res.robot;
        row["n_frames"] = res.q.rows();
        rows.push_back(row);
        report["rows"].push_back(row);
        extra["config"] =
            config["path"].is_null() ? config["name"] : config["path"];
        extra["spheres"] = meta.value("spheres", Json(nullptr));
        extra["self_collision"] = meta.value("self_collision", Json(nullptr));
        report["extra"][name + "/" + f.stem().string()] = extra;
        frames += res.q.rows();
        std::cout << std::left << std::setw(20) << name << ' ' << std::setw(26)
                  << f.stem().string() << " limb " << std::right << std::setw(5)
                  << fixed(row["limb_err_mean_deg"], 2) << " deg  EE "
                  << std::setw(5)
                  << fixed(row["ee_err_m"].get<double>() * 100, 2)
                  << " cm  foot>1/2mm " << std::setw(5)
                  << fixed(row["foot_pen_frac"].get<double>() * 100, 2) << '/'
                  << std::setw(5)
                  << fixed(row["foot_pen_frac_2mm"].get<double>() * 100, 2)
                  << "%  worst " << std::setw(4)
                  << fixed(row["foot_pen_max_m"].get<double>() * 1000, 1)
                  << " mm (bench "
                  << fixed(row["bench_foot_pen_max_m"].get<double>() * 1000, 1)
                  << ")  body>1mm " << std::setw(5)
                  << fixed(row["body_pen_frac"].get<double>() * 100, 2)
                  << "%  self " << std::setw(5)
                  << fixed(row["self_coll_frac"].get<double>() * 100, 2)
                  << "%  jl " << fixed(row["jl_frac"].get<double>() * 100, 2)
                  << "%  jumps " << row["step_events"] << '\n';
      }
      if (summary.empty() && !rows.empty() && all_solve) {
        summary["solve_s"] = solve;
        summary["solve_fps"] = frames / solve;
      }
      Json timing = Json::object(), settings = Json::object();
      for (auto k : {"solve_fps", "solve_s", "compile_s", "devices"})
        timing[k] = summary.value(k, Json(nullptr));
      for (auto k : {"robot", "config", "spheres", "self_collision", "floor"})
        settings[k] = summary.value(k, Json(nullptr));
      auto rel = fs::absolute(run).lexically_relative(fs::absolute(repo));
      std::string shown = rel.empty() || *rel.begin() == ".."
                              ? run.filename().string()
                              : rel.generic_string();
      report["runs"][name] = {
          {"dir", shown},
          {"clips", rows.size()},
          {"frames", frames},
          {"summary", eval::summarize(rows)},
          {"summary_frame_weighted", eval::summarize(rows, true)},
          {"timing", timing},
          {"settings", settings}};
    }
    report["eval_s"] = std::chrono::duration<double>(Clock::now() - t0).count();
    std::ofstream jf(out / "eval.json"), md(out / "eval.md");
    if (!jf || !md)
      throw std::runtime_error("cannot write evaluation reports");
    jf << result_json(value(report), 1);
    md << markdown(title, report);
    std::cout << "wrote " << (out / "eval.md").filename().string() << " ("
              << report["rows"].size() << " rows, "
              << fixed(report["eval_s"], 1) << " s)\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "eval locomotion: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr
