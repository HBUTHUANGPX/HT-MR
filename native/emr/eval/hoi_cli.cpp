#include "hoi_cli.hpp"
#include "emr/config/registry.hpp"
#include "emr/hoi/hoi_clips.hpp"
#include "emr/hoi/native_hand_scenes.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "hoi_humoto_input.hpp"
#include "hoi_io.hpp"
#include "hoi_metrics.hpp"
#include "hoi_reports.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sched.h>
#include <set>
#include <sstream>
#include <sys/wait.h>
#include <unistd.h>
namespace htmr::emr {
namespace {
namespace fs = std::filesystem;
using namespace eval::hoi_eval;
struct Options {
  std::vector<std::string> runs, clips{"hoi_small17"};
  std::map<std::string, std::string> values;
  std::set<std::string> flags;
};
Options parse(int argc, char **argv) {
  Options o;
  const std::set<std::string> flags{
      "--groups", "--by-tag", "--no-f1", "--overwrite", "--allow-scaled-object",
      "--worker"};
  const std::set<std::string> values{"--out", "--metrics", "--floating-ref",
                                     "--cores"};
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i];
    if (flags.count(k))
      o.flags.insert(k);
    else if (k == "--clips") {
      o.clips.clear();
      while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
        o.clips.emplace_back(argv[++i]);
      if (o.clips.empty())
        throw std::invalid_argument("--clips requires values");
    } else if (k == "--run" || values.count(k)) {
      if (++i == argc)
        throw std::invalid_argument("missing value for " + k);
      if (k == "--run")
        o.runs.emplace_back(argv[i]);
      else
        o.values[k] = argv[i];
    } else
      throw std::invalid_argument("unknown option " + k);
  }
  if (o.runs.empty())
    throw std::invalid_argument("--run is required");
  return o;
}
std::vector<int> cores(const std::string &s) {
  std::vector<int> out;
  std::istringstream in(s);
  std::string v;
  while (std::getline(in, v, ',')) {
    auto p = v.find('-');
    int a = std::stoi(v),
        b = p == std::string::npos ? a : std::stoi(v.substr(p + 1));
    if (a < 0 || b < a || b >= CPU_SETSIZE)
      throw std::invalid_argument("invalid --cores");
    for (int k = a; k <= b; ++k)
      out.push_back(k);
  }
  return out;
}
HoiMetricInput load_clip(const hoi::ClipEntry &e, const EmrRoots &r,
                         const fs::path &repo, std::optional<size_t> max) {
  HoiMetricInput out;
  out.cache_root = r.cache;
  auto models =
      environment_root("EMR_BODY_MODELS_DIR", r.data / "body_models", repo);
  auto mano = environment_root("EMR_MANO_DIR", r.data / "body_models", repo);
  if (e.dataset == "grab") {
    hoi::GrabInputOptions o;
    o.window = e.window;
    o.max_frames = max;
    out.input = hoi::load_grab_hoi_input(
        e.sequence,
        environment_root("EMR_GRAB_DIR", r.data / "raw_datasets/dexterous/grab",
                         repo),
        models, mano, o);
    out.part_names = {"object"};
  } else if (e.dataset == "humoto") {
    HumotoMetricInputOptions options;
    options.converted_root = r.data / "datasets/hoi/humoto_smplx";
    options.body_models = models;
    options.mano_models = mano;
    options.cache_root = r.cache;
    options.window = e.window;
    options.max_frames = max;
    out = load_humoto_metric_input(e.sequence, options);
  } else {
    hoi::NativeHoiInputOptions o;
    o.window = e.window;
    o.max_frames = max;
    o.body_models = models;
    o.mano_models = mano;
    hoi::NativeHoiInput n;
    n = hoi::load_arctic_hoi_input(
        environment_root("EMR_ARCTIC_DIR",
                         r.data / "raw_datasets/dexterous/arctic", repo),
        e.sequence, o);
    if (!n.body)
      throw std::runtime_error("HOI evaluation requires source body motion");
    out.input.body = n.body->motion;
    out.input.object = n.object;
    out.input.object_mesh = n.object_mesh;
    out.input.source_frames = n.source_frames;
    out.input.meta = n.metadata;
    for (int s = 0; s < 2; ++s) {
      out.input.hands[s] = n.hands[s].world;
      out.input.rest_hands[s] = n.hands[s].rest;
      out.input.hand_template[s] = n.hands[s].template_name;
      out.input.mano_inputs[s] = n.hands[s].reposing;
      out.input.mano_templates[s] = n.hands[s].template_vertices;
      out.input.mano_models[s] = n.hands[s].model;
    }
    out.parts = hoi::native_hoi_hand_scenes(n)[0].contact.bodies;
    for (auto i : n.selected_bodies)
      out.part_names.push_back(n.raw_bodies.at(i).name);
  }
  if (e.dataset == "grab" || e.dataset == "arctic") {
    for (int side = 0; side < 2; ++side) {
      DexterousBenchInputOptions options;
      options.dataset = e.dataset;
      options.repository_root = repo;
      options.root = environment_root(
          e.dataset == "grab" ? "EMR_GRAB_DIR" : "EMR_ARCTIC_DIR",
          r.data / "raw_datasets/dexterous" / e.dataset, repo);
      options.mano_models = mano;
      options.cache_dir = r.cache / "grab_anchors";
      options.window = e.window;
      options.max_frames = max;
      options.contact_hands = "both";
      options.crop = e.window ? "none" : "contact";
      options.side = side ? "left" : "right";
      out.dexterous[side] = prepare_dexterous_bench_input(e.sequence, options);
      auto metadata = from_value(out.dexterous[side]->metadata);
      if (metadata.at("source_frames").get<std::vector<int64_t>>() !=
          out.input.source_frames)
        throw std::runtime_error(
            "HOI source body and hand contact crops differ");
      if (side == 0) {
        out.input.meta.set("object_open_cavity",
                           to_value(e.dataset == "arctic"
                                        ? Json(false)
                                        : metadata.at("object_open_cavity")));
        out.input.meta.set("hand_template",
                           to_value(metadata.at("hand_template")));
      }
    }
  }
  out.tags = e.tags.empty() ? std::vector<std::string>{e.dataset == "arctic"
                                                           ? "articulated"
                                                           : "rigid"}
                            : e.tags;
  out.input.meta.set("source_frames", to_value(Json(out.input.source_frames)));
  out.input.meta.set("tags", to_value(Json(out.tags)));
  out.input.meta.set("clip_id", umr::Value::string(e.id()));
  out.input.meta.set("dataset", umr::Value::string(e.dataset));
  out.input.meta.set("sequence", umr::Value::string(e.sequence));
  return out;
}
std::string python_json(const Json &value) {
  auto text = value.dump(-1, ' ', true);
  std::string out;
  bool quoted = false, escaped = false;
  for (char c : text) {
    out += c;
    if (quoted) {
      if (escaped)
        escaped = false;
      else if (c == '\\')
        escaped = true;
      else if (c == '"')
        quoted = false;
    } else if (c == '"')
      quoted = true;
    else if (c == ':' || c == ',')
      out += ' ';
  }
  return out;
}
std::string show(const fs::path &p, const fs::path &repo) {
  auto r = fs::absolute(p).lexically_normal().lexically_relative(
      fs::absolute(repo).lexically_normal());
  return !r.empty() && *r.begin() != ".." ? r.generic_string()
                                          : p.filename().string();
}
} // namespace
int hoi_eval_main(int argc, char **argv) {
  try {
    // argparse accepts both --option value and --option=value.
    // Normalize once so worker argument filtering follows the same grammar.
    std::vector<std::string> normalized;
    for (int i = 0; i < argc; ++i) {
      std::string token = argv[i];
      auto equal = token.find('=');
      if (i && token.starts_with("--") && equal != std::string::npos) {
        normalized.push_back(token.substr(0, equal));
        normalized.push_back(token.substr(equal + 1));
      } else
        normalized.push_back(std::move(token));
    }
    std::vector<char *> pointers;
    for (auto &token : normalized)
      pointers.push_back(token.data());
    argc = int(pointers.size());
    argv = pointers.data();

    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--help" || std::string(argv[i]) == "-h") {
        std::cout << "Usage: emr-native eval hoi --run NAME=DIR [--clips ID "
                     "...] [--out PATH]\n  --groups --by-tag --metrics FILE "
                     "--no-f1 --overwrite\n  --floating-ref DIR "
                     "--allow-scaled-object --cores CORES --worker\n";
        return 0;
      }
    auto a = parse(argc, argv);
    auto repo =
        environment_root("HTMR_EMR_ROOT",
                         cli_repository_root(fs::canonical("/proc/self/exe"),
                                             HTMR_EMR_SOURCE_ROOT),
                         fs::current_path());
    auto roots = emr_roots(repo);
    auto entries = hoi::expand(a.clips, roots.config);
    Json runs = Json::object();
    for (auto &r : a.runs) {
      auto pos = r.find('=');
      auto name = r.substr(0, pos);
      auto d = pos == std::string::npos ? name : r.substr(pos + 1);
      if (d.empty())
        d = name;
      runs[name] = (roots.outputs / fs::path(d)).string();
    }
    auto cfg =
        load_metrics_config(a.values.count("--metrics")
                                ? fs::path(a.values.at("--metrics"))
                                : roots.config / "benchmarks/hoi_metrics.json");
    auto cpus = cores(a.values["--cores"]);
    if (!a.flags.count("--worker") && cpus.size() > 1) {
      std::vector<pid_t> children;
      for (size_t k = 0; k < cpus.size() && k < entries.size(); ++k) {
        std::vector<std::string> cmd{fs::canonical("/proc/self/exe").string(),
                                     "eval", "hoi", "--worker"};
        for (int i = 1; i < argc; ++i) {
          std::string v = argv[i];
          if (v == "--cores") {
            ++i;
            continue;
          }
          if (v == "--clips") {
            while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
              ++i;
            continue;
          }
          cmd.push_back(v);
        }
        cmd.insert(cmd.end(), {"--cores", std::to_string(cpus[k]), "--clips"});
        for (size_t j = k; j < entries.size(); j += cpus.size())
          cmd.push_back(entries[j].id());
        pid_t pid = fork();
        if (pid < 0)
          throw std::runtime_error("fork failed");
        if (pid == 0) {
          for (auto key :
               {"OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"})
            setenv(key, "1", 1);
          std::vector<char *> av;
          for (auto &v : cmd)
            av.push_back(v.data());
          av.push_back(nullptr);
          execv(av[0], av.data());
          _exit(127);
        }
        children.push_back(pid);
      }
      bool failed = false;
      for (auto pid : children) {
        int status = 0;
        if (waitpid(pid, &status, 0) < 0 || !WIFEXITED(status) ||
            WEXITSTATUS(status))
          failed = true;
      }
      if (failed) {
        std::cerr << "workers failed\n";
        return 1;
      }
    } else {
      if (cpus.size() == 1) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpus[0], &set);
        if (sched_setaffinity(0, sizeof(set), &set))
          throw std::runtime_error("sched_setaffinity failed");
      }
      at::set_num_threads(1);
      std::map<std::string, RobotContext> contexts;
      std::optional<HoiMetricInput> clip;
      std::string clipkey;
      for (auto &e : entries)
        for (auto it = runs.begin(); it != runs.end(); ++it) {
          fs::path dir = it.value().get<std::string>(),
                   source = dir / (e.name() + ".json"),
                   ev = dir / "eval" / (e.name() + ".json");
          if (!fs::is_regular_file(source) ||
              (fs::is_regular_file(ev) && !a.flags.count("--overwrite")))
            continue;
          auto result = load_hoi_result(source);
          auto meta = from_value(result.meta);
          std::optional<size_t> max;
          if (meta.contains("max_frames") && !meta["max_frames"].is_null())
            max = meta["max_frames"].get<size_t>();
          auto key = e.id() + ":" + (max ? std::to_string(*max) : "None");
          if (!clip || key != clipkey) {
            clip = load_clip(e, roots, repo, max);
            clipkey = key;
          }
          if (!contexts.count(result.robot))
            contexts.emplace(
                result.robot,
                build_context(roots.config, roots.assets, result.robot));
          auto start = std::chrono::steady_clock::now();
          FloatingReference floating;
          if (a.values.count("--floating-ref")) {
            auto p = roots.outputs / a.values.at("--floating-ref") /
                     (e.name() + ".json");
            if (fs::is_regular_file(p)) {
              auto ref = load_hoi_result(p);
              for (int s = 0; s < 2; ++s) {
                auto name = std::string("floating_q_") + (s ? "left" : "right");
                for (auto &[key, array] : ref.extra)
                  if (key == name)
                    floating[s] = result_matrix(array);
              }
            }
          }
          auto row =
              evaluate_result(result, *clip, contexts.at(result.robot), cfg,
                              floating, a.flags.count("--allow-scaled-object"),
                              !a.flags.count("--no-f1"));
          row["eval_s"] = std::chrono::duration<double>(
                              std::chrono::steady_clock::now() - start)
                              .count();
          write_json(ev, row);
          std::string failed;
          for (auto g = row["gates"].begin(); g != row["gates"].end(); ++g)
            if (g.value() == false) {
              if (!failed.empty())
                failed += ", ";
              failed += g.key();
            }
          std::cout << it.key() << " " << e.name() << ": pass " << std::fixed
                    << std::setprecision(0) << row["pass"].get<double>()
                    << " round two " << row["pass_r2"].get<double>()
                    << " (failed: " << (failed.empty() ? "-" : failed)
                    << ") within10 "
                    << row.value("hands_within10", Json()).dump()
                    << " contact5 "
                    << row.value("hands_contact5", Json()).dump() << " ("
                    << row["eval_s"].get<double>() << " s)" << std::endl;
        }
      if (a.flags.count("--worker"))
        return 0;
    }
    Json rows = Json::object();
    for (auto it = runs.begin(); it != runs.end(); ++it)
      rows[it.key()] = Json::array();
    for (auto &e : entries)
      for (auto it = runs.begin(); it != runs.end(); ++it) {
        auto p = fs::path(it.value().get<std::string>()) / "eval" /
                 (e.name() + ".json");
        if (fs::is_regular_file(p))
          rows[it.key()].push_back(read_json(p));
      }
    Json groups = Json::object();
    groups["all"] = Json::array();
    for (auto &e : entries)
      groups["all"].push_back(e.name());
    if (a.flags.count("--groups"))
      for (auto &i : a.clips) {
        auto path = hoi::clip_list_path(i, roots.config);
        if (!fs::is_regular_file(path))
          continue;
        auto raw = read_json(path);
        auto gs = hoi::read_groups(i, roots.config);
        if (raw.contains("groups"))
          for (auto it = raw["groups"].begin(); it != raw["groups"].end(); ++it)
            groups[it.key()] = gs.at(it.key());
      }
    if (a.flags.count("--by-tag"))
      for (auto &e : entries)
        for (auto &t : e.tags) {
          auto k = "tag:" + t;
          if (!groups.contains(k))
            groups[k] = Json::array();
          groups[k].push_back(e.name());
        }
    Json pooled = Json::object();
    std::vector<std::string> texts;
    for (auto g = groups.begin(); g != groups.end(); ++g) {
      auto names = g.value().get<std::vector<std::string>>();
      std::set<std::string> wanted(names.begin(), names.end());
      Json summ = Json::object(), missing = Json::object();
      for (auto r = rows.begin(); r != rows.end(); ++r) {
        Json selected = Json::array();
        auto absent = wanted;
        for (auto &row : r.value()) {
          auto name = row.at("clip").get<std::string>();
          absent.erase(name);
          if (wanted.count(name))
            selected.push_back(row);
        }
        if (!selected.empty())
          summ[r.key()] = summarize(selected, cfg);
        if (!absent.empty())
          missing[r.key()] =
              std::vector<std::string>(absent.begin(), absent.end());
      }
      pooled[g.key()] = summ;
      texts.push_back(markdown_table(
          summ, g.key() + " (" + std::to_string(names.size()) + " clips)",
          cfg));
      if (!missing.empty())
        texts.push_back("Missing results: " + python_json(missing) + "\n");
    }
    texts.push_back(per_clip_table(
        rows, groups["all"].get<std::vector<std::string>>(), cfg));
    std::string report;
    for (size_t i = 0; i < texts.size(); ++i) {
      if (i)
        report += '\n';
      report += texts[i];
    }
    std::cout << report << '\n';
    if (a.values.count("--out")) {
      auto out = roots.outputs / a.values.at("--out");
      fs::create_directories(out.parent_path());
      auto md = out;
      md.replace_extension(".md");
      std::ofstream(md) << report;
      Json display = Json::object();
      for (auto r = runs.begin(); r != runs.end(); ++r)
        display[r.key()] = show(r.value().get<std::string>(), repo);
      out.replace_extension(".json");
      write_json(
          out,
          Json{{"runs", display}, {"clips", a.clips}, {"summary", pooled}});
      std::cout << "wrote " << show(md, repo) << '\n';
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "emr-native eval hoi: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr
