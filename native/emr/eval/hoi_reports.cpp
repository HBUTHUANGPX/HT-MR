#include "hoi_reports.hpp"
#include "emr/config/registry.hpp"
#include "emr/locomotion/cli_options.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
namespace htmr::emr::eval::hoi_eval {
Json from_value(const umr::Value &v) {
  using K = umr::Value::Kind;
  switch (v.kind) {
  case K::Null:
    return nullptr;
  case K::Bool:
    return v.boolean;
  case K::String:
    return v.text;
  case K::Integer:
    return Json::parse(v.text);
  case K::Float:
    return v.real;
  case K::Array: {
    auto out = Json::array();
    for (auto &x : v.items)
      out.push_back(from_value(x));
    return out;
  }
  case K::Object: {
    auto out = Json::object();
    for (auto &[k, x] : v.entries)
      out[k] = from_value(x);
    return out;
  }
  default:
    throw std::invalid_argument("binary value in HOI evaluation JSON");
  }
}
umr::Value to_value(const Json &j) {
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
  auto out = j.is_array() ? V::array() : V::object();
  if (j.is_array())
    for (auto &v : j)
      out.items.push_back(to_value(v));
  else
    for (auto it = j.begin(); it != j.end(); ++it)
      out.set(it.key(), to_value(it.value()));
  return out;
}
Json read_json(const std::filesystem::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::invalid_argument("cannot read " + p.string());
  return from_value(
      umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {})));
}
void write_json(const std::filesystem::path &p, const Json &j) {
  if (!p.parent_path().empty())
    std::filesystem::create_directories(p.parent_path());
  std::ofstream f(p);
  f << j.dump(1) << '\n';
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
}
Json load_metrics_config(const std::filesystem::path &path) {
  if (!path.empty())
    return read_json(path);
  auto root = environment_root("HTMR_EMR_ROOT", HTMR_EMR_SOURCE_ROOT,
                               std::filesystem::current_path());
  return read_json(emr_roots(root).config / "benchmarks/hoi_metrics.json");
}
namespace {
Json get(const Json &j, const std::string &k) {
  auto i = j.find(k);
  return i == j.end() ? Json(nullptr) : *i;
}
double number(const Json &j) {
  return j.is_boolean() ? double(j.get<bool>()) : j.get<double>();
}
bool truth(const Json &j) {
  if (j.is_null())
    return false;
  if (j.is_boolean())
    return j.get<bool>();
  if (j.is_number())
    return number(j) != 0;
  return !j.empty();
}
Json check(const Json &v, const std::string &op, double limit) {
  if (v.is_null())
    return nullptr;
  double x = number(v);
  return op == ">=" ? x >= limit : op == "<=" ? x <= limit : x == limit;
}
std::string join(const std::vector<std::string> &v, const std::string &sep) {
  std::string s;
  for (size_t i = 0; i < v.size(); ++i) {
    if (i)
      s += sep;
    s += v[i];
  }
  return s;
}
std::string round_two(const Json &r, const Json &cfg) {
  if (!r.contains("pass_r2"))
    return "–";
  if (truth(r["pass_r2"]))
    return "pass";
  std::vector<std::string> failed;
  for (auto &g : cfg.at("gates"))
    if (g.value("round", 1) == 2) {
      auto v = get(r.value("gates", Json::object()), g.at("name"));
      if (v.is_boolean() && !v.get<bool>())
        failed.push_back(g.at("name"));
    }
  return "fail" +
         (failed.empty() ? std::string{} : " (" + join(failed, ", ") + ")");
}
} // namespace
Json check_gates(const Json &row, const Json &config) {
  auto gates = Json::object();
  for (auto &g : config.at("gates"))
    gates[g.at("name").get<std::string>()] =
        check(get(row, g.at("key")), g.at("op"), g.at("value"));
  return gates;
}
Json pass_keys(const Json &gates, const Json &config) {
  std::set<std::string> r1;
  for (auto &g : config.at("gates"))
    if (g.value("round", 1) == 1)
      r1.insert(g.at("name"));
  bool p1 = true, p2 = true;
  for (auto it = gates.begin(); it != gates.end(); ++it)
    if (it->is_boolean() && !it->get<bool>()) {
      p2 = false;
      if (r1.contains(it.key()))
        p1 = false;
    }
  return {{"pass", p1 ? 100. : 0.}, {"pass_r2", p2 ? 100. : 0.}};
}
Json summarize(const Json &rows, const Json &cfg) {
  Json out = {{"clips", rows.size()}};
  for (auto &group : cfg.at("groups"))
    for (auto &r : group.at("rows")) {
      auto key = r.at("key").get<std::string>(),
           how = r.value("pool", std::string("mean"));
      auto tag = key + (how == "max" ? "@worst" : "");
      if (how == "fps") {
        double frames = 0, s = 0;
        for (auto &row : rows)
          if (truth(get(row, "solve_s"))) {
            frames += number(row.at("frames"));
            s += number(row.at("solve_s"));
          }
        out[tag] = s ? Json(frames / s) : Json(nullptr);
        continue;
      }
      double sum = 0, weight = 0, maximum = -INFINITY;
      size_t count = 0;
      for (auto &row : rows) {
        auto v = get(row, key);
        if (v.is_null())
          continue;
        double x = number(v);
        ++count;
        if (how.starts_with("pooled:")) {
          auto w = get(row, how.substr(7));
          double n = truth(w) ? number(w) : 0;
          sum += x * n;
          weight += n;
        } else
          sum += x;
        maximum = std::isnan(x)
                      ? x
                      : (std::isnan(maximum) ? maximum : std::max(maximum, x));
      }
      if (!count)
        out[tag] = nullptr;
      else if (how == "mean")
        out[tag] = sum / count;
      else if (how == "sum")
        out[tag] = sum;
      else if (how == "max")
        out[tag] = maximum;
      else if (how.starts_with("pooled:"))
        out[tag] = weight ? Json(sum / weight) : Json(nullptr);
    }
  out["gate_pass"] = Json::object();
  for (auto &g : cfg.at("gates")) {
    double sum = 0;
    size_t n = 0;
    std::string k = g.at("name");
    for (auto &r : rows) {
      auto v = get(r.value("gates", Json::object()), k);
      if (!v.is_null()) {
        sum += number(v);
        ++n;
      }
    }
    out["gate_pass"][k] = n ? Json(100. * sum / n) : Json(nullptr);
  }
  int p1 = 0, p2 = 0;
  bool all = true;
  for (auto &r : rows) {
    p1 += truth(get(r, "pass"));
    p2 += truth(get(r, "pass_r2"));
    all &= r.contains("pass_r2");
  }
  out["pass_count"] = p1;
  out["pass_r2_count"] = all ? Json(p2) : Json(nullptr);
  out["targets"] = Json::object();
  for (auto &t : cfg.value("targets", Json::array()))
    out["targets"][t.at("key").get<std::string>()] =
        check(get(out, t.at("key")), t.at("op"), t.at("value"));
  return out;
}
std::string format_metric(const Json &v) {
  if (v.is_null())
    return "–";
  if (v.is_number_float()) {
    double x = v.get<double>();
    if (std::isnan(x))
      return "nan";
    if (std::isinf(x))
      return x < 0 ? "-inf" : "inf";
    std::ostringstream s;
    s << std::fixed
      << std::setprecision(std::abs(x) >= 1000 ? 0
                           : std::abs(x) < 10  ? 2
                                               : 1)
      << x;
    return s.str();
  }
  if (v.is_string())
    return v.get<std::string>();
  if (v.is_boolean())
    return v.get<bool>() ? "True" : "False";
  return v.dump();
}
std::string markdown_table(const Json &summaries, const std::string &title,
                           const Json &cfg) {
  std::vector<std::string> methods;
  for (auto it = summaries.begin(); it != summaries.end(); ++it)
    methods.push_back(it.key());
  std::vector<std::string> lines{title.empty() ? "" : "### " + title, "",
                                 "| Metric | " + join(methods, " | ") + " |",
                                 "|---|"};
  for (size_t i = 0; i < methods.size(); ++i)
    lines.back() += "---:|";
  auto row = [&](const std::string &label, auto fn) {
    std::vector<std::string> vals;
    for (auto &m : methods)
      vals.push_back(fn(summaries.at(m)));
    lines.push_back("| " + label + " | " + join(vals, " | ") + " |");
  };
  for (auto &g : cfg.at("groups")) {
    std::string line = "| **" + g.at("name").get<std::string>() + "** |";
    for (size_t i = 0; i < methods.size(); ++i)
      line += " |";
    lines.push_back(line);
    for (auto &r : g.at("rows")) {
      auto tag =
          r.at("key").get<std::string>() +
          (r.value("pool", std::string("mean")) == "max" ? "@worst" : "");
      row(r.at("label"), [&](auto &s) { return format_metric(get(s, tag)); });
    }
  }
  std::string line = "| **Gates: clips passing (%)** |";
  for (size_t i = 0; i < methods.size(); ++i)
    line += " |";
  lines.push_back(line);
  for (auto &g : cfg.at("gates"))
    row(g.at("label"), [&](auto &s) {
      return format_metric(get(s.at("gate_pass"), g.at("name")));
    });
  row("Clips", [](auto &s) { return format_metric(s.at("clips")); });
  row("**Clips passing: round-one gates / round two (every gate)**",
      [](auto &s) {
        return format_metric(s.value("pass_count", Json("–"))) + " / " +
               format_metric(get(s, "pass_r2_count")) + " of " +
               format_metric(s.at("clips"));
      });
  lines.push_back("");
  lines.push_back(
      "Metric definitions, thresholds and gates: "
      "`configs/benchmarks/hoi_metrics.json` (" +
      cfg.value("spec", std::string{}) +
      "). A clip passes when every gate holds (a gate without data, e.g. no "
      "contact frames, counts as held); the round-one count (`pass`) uses the "
      "round-one gates only, the round-two count (`pass_r2`) every gate.");
  return join(lines, "\n") + "\n";
}
std::string per_clip_table(const Json &rows,
                           const std::vector<std::string> &names,
                           const Json &cfg) {
  std::vector<std::string> lines{
      "### Per clip", "",
      "| clip | run | round-one gates | round two | hand-object max (mm) / > 5 "
      "mm frames | hand-object class | Contact@2/P3 | Contact@5/P2 | within10 "
      "| near within10 (worst hand) | hover run (frames) | far false contact "
      "(%, worst hand) | hand-hand max (mm) | body-object max (mm) |",
      "|---|---|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"};
  const std::map<std::string, std::string> labels{
      {"margin", "pass (margin)"},
      {"marginal_pass", "pass (marginal)"},
      {"marginal_fail", "fail (marginal)"},
      {"fail", "fail"}};
  for (auto &n : names)
    for (auto it = rows.begin(); it != rows.end(); ++it) {
      auto r = std::find_if(it->begin(), it->end(),
                            [&](auto &x) { return x.at("clip") == n; });
      if (r == it->end())
        continue;
      auto cls = r->value("hand_obj_class", std::string{});
      auto label = labels.find(cls);
      std::string line =
          "| " + n + " | " + it.key() + " | " +
          (truth(get(*r, "pass")) ? "pass" : "fail") + " | " +
          round_two(*r, cfg) + " | " + format_metric(get(*r, "hands_obj_max")) +
          " / " + format_metric(r->value("hands_obj_frames_gt5", Json("–"))) +
          " | " + (label == labels.end() ? "–" : label->second) + " |";
      for (auto k :
           {"hands_contact2_p3", "hands_contact5_p2", "hands_within10",
            "gate_near_within10_min", "hands_near_hover_run_max",
            "gate_far_false_contact_max", "hand_hand_max", "body_obj_max"})
        line += " " + format_metric(get(*r, k)) + " |";
      lines.push_back(line);
    }
  return join(lines, "\n") + "\n";
}
} // namespace htmr::emr::eval::hoi_eval
