#pragma once
#include "test_support.hpp"
namespace htmr::emr::eval_test {
inline const std::filesystem::path workspace = "/home/ubuntu/HPX_LOCO_2";
inline const std::filesystem::path reference = workspace / "htmr-reference-emr";
inline const std::vector<std::string> cases_a = {"locomotion",
                                                 "locomotion-reference",
                                                 "locomotion-multi-shared",
                                                 "compare",
                                                 "objective",
                                                 "certified-exact",
                                                 "certified-certified",
                                                 "certified-compare"};
inline const std::vector<std::string> cases_b = {
    "hoi-overwrite",     "hoi-cache",        "hoi-no-f1",
    "hoi-scaled-guard",  "hoi-scaled-allow", "hoi-workers",
    "hand-active",       "certified-exact",  "certified-certified",
    "certified-compare", "locomotion-h2"};
inline bool starts(const std::string &s, const std::string &p) {
  return s.rfind(p, 0) == 0;
}
inline J row_hashes(const std::filesystem::path &r) {
  J h = J::object();
  for (auto &s : files(r)) {
    std::filesystem::path p = s;
    if (p.extension() == ".json" && p.parent_path().filename() == "eval")
      h[s] = sha(r / s);
  }
  return h;
}
inline std::filesystem::path sealed_candidate(const std::filesystem::path &root, const J &manifest,
                                 const std::filesystem::path &relative) {
  need(!relative.empty() && !relative.is_absolute(), "invalid candidate path");
  for (const auto &part : relative)
    need(part != "..", "candidate traversal");
  const auto key = relative.generic_string();
  const auto &inventory = manifest.at("files");
  need(inventory.is_object() && inventory.contains(key),
       "unsealed export candidate: " + key);
  need(sha(root / relative) == inventory.at(key).get<std::string>(),
       "frozen candidate hash mismatch: " + key);
  return root / relative;
}
inline void validate_manifest(const std::filesystem::path &root, const J &m) {
  need(m.at("origin") == "independent-original-emr", "reference origin");
  need(!m.at("files").empty(), "empty frozen reference");
  for (auto i = m.at("files").begin(); i != m.at("files").end(); ++i) {
    std::filesystem::path rel = i.key();
    need(!rel.is_absolute(), "absolute manifest path");
    for (auto &c : rel)
      need(c != "..", "manifest traversal");
    need(sha(root / rel) == i.value().get<std::string>(),
         "frozen reference changed: " + rel.string());
  }
}
inline void stability(const std::filesystem::path &base, bool b) {
  auto manifest = read(base / "cpp-reference-manifest.json");
  validate_manifest(base, manifest);
  if (b) {
    need(exact(hashes(base / "fixtures", true),
               read(base / "fixture-hashes.json")),
         "frozen fixtures changed");
    auto rows = base / "python/hoi-overwrite/rows";
    for (auto &s : files(rows))
      if (std::filesystem::path(s).extension() == ".json")
        for (auto c : {"hoi-cache", "hoi-no-f1", "hoi-workers"})
          need(exact(read(rows / s).at("self_pairs"),
                     read(base / "python" / c / "rows" / s).at("self_pairs")),
               "nondeterministic reference self_pairs: " + s);
  }
}
inline void prepare_checks(const std::filesystem::path &base, bool b) {
  stability(base, b);
  if (!b)
    return;
  auto evidence = read(base / "active-contact-evidence.json");
  for (auto &row : evidence) {
    for (auto field : {"contact_frames", "active_anchor_count"}) {
      long double n = 0;
      for (auto &v : row.at(field))
        n += num(v);
      need(n > 0, "empty active contact evidence");
    }
  }
  for (auto method : {"hand_first", "decoupled"})
    for (auto clip : {"s1_active", "arctic_s01_box_use_01"}) {
      auto p = base / "fixtures/hoi" / method / (std::string(clip) + ".json");
      need(read(p).at("robot") == (std::string(method) == "decoupled"
                                       ? "unitree_g1_sharpa_wave"
                                       : "unitree_h2_sharpa_wave"),
           "fixture robot");
      p.replace_extension(".npz");
      auto z = umr::load_cache(p);
      std::map<std::string, umr::Array> a(z.begin(), z.end());
      need(a.at("q").shape.at(0) == 4 && a.at("frames").shape.at(0) == 4,
           "fixture frame count");
      if (std::string(method) == "decoupled")
        for (auto side : {"right", "left"})
          need(a.count(std::string("extra_floating_q_") + side),
               "floating reference missing");
    }
  auto z =
      umr::load_cache(base / "fixtures/hand/grab_runs_active/s1_active.npz");
  bool active = false;
  for (auto &[k, v] : z)
    if (k == "anchors_active") {
      auto a = umr::contiguous_array(v);
      for (size_t i = 0; i < a.nbytes / a.itemsize; ++i)
        active |= numeric(a, i) != 0;
    }
  need(active, "hand fixture has no active anchors");
}
inline void behavior(const std::filesystem::path &snapshot, const std::string &name) {
  size_t n = 0;
  for (auto &s : files(snapshot / "rows")) {
    if (std::filesystem::path(s).extension() != ".json")
      continue;
    ++n;
    auto row = read(snapshot / "rows" / s);
    need(num(row.at("hands_contact_frames")) > 0,
         "contact fixture has no contact frames");
    if (name == "hoi-no-f1")
      for (auto side : {"right", "left", "hands"})
        need(row.at(std::string(side) + "_f1_5").is_null(), "no-f1 contract");
    if (starts(name, "hoi-scaled")) {
      need(row.at("object_scale_not_1") == true, "scaled flag");
      for (auto side : {"right", "left", "hands"})
        need(row.at(std::string(side) + "_wrist_pos_obj").is_null() ==
                 (name == "hoi-scaled-guard"),
             "scaled guard");
    }
  }
  need(n == (starts(name, "hoi-scaled") ? 2 : 4), "missing per-run clip rows");
}
inline void run_cases(const std::filesystem::path &base, bool b,
                      const std::vector<std::string> &selected,
                      const std::filesystem::path &binary, double timeout) {
  auto manifest = read(base / "cases.json"),
       env = read(base / "environment.json");
  auto dest = base / "native", work = base / "work", runs = work / "runs";
  std::filesystem::create_directories(dest);
  std::filesystem::remove_all(std::filesystem::path(env.at("EMR_CACHE_DIR").get<std::string>()));
  if (b) {
    std::filesystem::remove_all(runs);
    if (std::any_of(selected.begin(), selected.end(),
                    [](auto &s) { return starts(s, "hoi-"); }))
      htmr::emr::eval_test::copy(base / "fixtures/hoi", runs);
    else
      std::filesystem::create_directories(runs);
    for (auto &e : std::filesystem::directory_iterator(runs))
      if (e.is_directory())
        std::filesystem::remove_all(e.path() / "eval");
  } else if (selected != cases_a && std::filesystem::exists(dest / "cache"))
    htmr::emr::eval_test::copy(dest / "cache", work / "cache");
  // Invalidate every selected result before starting. An interrupted deadline
  // must never compare against a successful snapshot from a previous run.
  for (const auto &name : selected) {
    std::filesystem::remove(dest / (name + ".command.json"));
    std::filesystem::remove_all(dest / name);
    if (!b)
      for (auto ext : {".json", ".md"})
        std::filesystem::remove(dest / (name + ext));
  }
  std::vector<std::string> failed;
  for (auto &name : selected) {
    need(std::chrono::steady_clock::now() < deadline,
         "total verification deadline");
    auto c = manifest.at(name);
    auto argv = c.at("argv").get<std::vector<std::string>>();
    auto product = (b ? work / "reports" : work) / name, snapshot = dest / name;
    std::filesystem::remove_all(snapshot);
    std::filesystem::remove(dest / (name + ".command.json"));
    if (!b)
      for (auto ext : {".json", ".md"})
        std::filesystem::remove(dest / (name + ext));
    if (name != "certified-compare") {
      std::filesystem::remove_all(product);
      for (auto ext : {".json", ".md"})
        std::filesystem::remove(std::filesystem::path(product.string() + ext));
    }
    if (b && name == "hoi-cache" && row_hashes(runs).empty()) {
      auto prior = dest / "hoi-overwrite/rows";
      need(std::filesystem::exists(prior), "run hoi-overwrite before hoi-cache");
      for (auto &s : files(prior))
        if (std::filesystem::path(s).extension() == ".json")
          htmr::emr::eval_test::copy(prior / s, runs / std::filesystem::path(s).parent_path() / "eval" /
                                         std::filesystem::path(s).filename());
    }
    if (name == "certified-compare")
      for (auto dep : {"certified-exact", "certified-certified"}) {
        auto src = dest / dep;
        if (b)
          src /= "output";
        auto target = (b ? work / "reports" : work) / dep;
        need(std::filesystem::exists(src), "run certified dependencies first");
        std::filesystem::remove_all(target);
        htmr::emr::eval_test::copy(src, target);
      }
    auto before = row_hashes(runs);
    std::vector<std::string> command{binary.string()};
    for (auto &v : c.at("native_prefix"))
      command.push_back(v.get<std::string>());
    command.insert(command.end(), argv.begin(), argv.end());
    auto started = std::chrono::steady_clock::now();
    int rc = run(command, reference, env, dest / (name + ".log"), timeout);
    J rec = {{"command", command},
             {"argv", argv},
             {"cwd", reference.string()},
             {"environment", env},
             {"returncode", rc},
             {"wall_s", std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - started)
                            .count()}};
    if (b) {
      rec["fixture_hashes"] = hashes(base / "fixtures", true);
      rec["input_hashes"] = hashes(base / "inputs", true);
      rec["source_sha256"] = sha(reference / c.at("script").get<std::string>());
      std::filesystem::create_directories(snapshot);
      if (std::filesystem::is_directory(product))
        htmr::emr::eval_test::copy(product, snapshot / "output");
      for (auto ext : {".json", ".md"})
        if (std::filesystem::exists(product.string() + ext))
          htmr::emr::eval_test::copy(product.string() + ext,
                          snapshot / (std::string("report") + ext));
      if (starts(name, "hoi-")) {
        for (auto &s : files(runs)) {
          std::filesystem::path p = s;
          if (p.extension() != ".json" || p.parent_path().filename() != "eval")
            continue;
          auto method = p.parent_path().parent_path().filename();
          if ((method == "scaled") != starts(name, "hoi-scaled"))
            continue;
          htmr::emr::eval_test::copy(runs / p, snapshot / "rows" / method / p.filename());
        }
        if (name == "hoi-cache") {
          rec["cache_unchanged"] =
              !before.empty() && exact(before, row_hashes(runs));
          if (rec["cache_unchanged"] != true)
            failed.push_back(name + ": cache rewritten");
        }
        if (rc == 0)
          try {
            behavior(snapshot, name);
            rec["behavior_checks"] = "passed";
          } catch (const std::exception &e) {
            rec["behavior_checks"] = e.what();
            failed.push_back(name + ": " + e.what());
          }
      }
    } else {
      J h = J::object();
      for (auto &s : files(base / "fixtures"))
        h["fixtures/" + s] = sha(base / "fixtures" / s);
      rec["fixture_sha256"] = h;
      rec["oracle_script_sha256"] =
          sha(reference / c.at("script").get<std::string>());
      rec["log"] = (dest / (name + ".log")).string();
      if (name != "certified-compare") {
        if (std::filesystem::is_directory(product))
          htmr::emr::eval_test::copy(product, snapshot);
        for (auto ext : {".json", ".md"})
          if (std::filesystem::exists(product.string() + ext))
            htmr::emr::eval_test::copy(product.string() + ext, dest / (name + ext));
      }
    }
    write(dest / (name + ".command.json"), rec);
    std::cout << name << ": rc=" << rc << std::endl;
    if (rc)
      failed.push_back(name);
  }
  if (!b && std::filesystem::exists(work / "cache")) {
    std::filesystem::remove_all(dest / "cache");
    htmr::emr::eval_test::copy(work / "cache", dest / "cache");
  }
  need(failed.empty(), "CLI/behavior failures; see native command records");
}
inline void compare_cases(const std::filesystem::path &base, bool b,
                          const std::vector<std::string> &selected) {
  J report = {{"absolute_tolerance", 1e-4},
              {"relative_tolerance", 0},
              {"cases", J::object()},
              {"failures", J::object()},
              {"passed", J::array()}};
  Stats total;
  for (auto &name : selected) {
    J detail = {{"artifacts", J::object()}, {"failures", J::array()}};
    Stats stats;
    auto a = base / "python", n = base / "native";
    auto fail = [&](const std::string &s) { detail["failures"].push_back(s); };
    try {
      auto x = read(a / (name + ".command.json")),
           y = read(n / (name + ".command.json"));
      need(x.at("returncode") == 0 && y.at("returncode") == 0, "CLI failed");
      std::vector<std::string> keys =
          b ? std::vector<std::string>{"argv",         "cwd",
                                       "environment",  "fixture_hashes",
                                       "input_hashes", "source_sha256"}
            : std::vector<std::string>{"argv", "cwd", "environment",
                                       "fixture_sha256",
                                       "oracle_script_sha256"};
      for (auto &k : keys)
        need(exact(x.at(k), y.at(k)), "command provenance differs: " + k);
      if (b && starts(name, "hoi-"))
        need(x.at("behavior_checks") == "passed" &&
                 y.at("behavior_checks") == "passed",
             "behavior checks");
      if (b && name == "hoi-cache")
        need(x.at("cache_unchanged") == true && y.at("cache_unchanged") == true,
             "cache rewritten");
    } catch (const std::exception &e) {
      fail(e.what());
    }
    auto artifact = [&](const std::filesystem::path &rel,
                        const std::vector<std::string> &dur) {
      try {
        auto pa = a / rel, pb = n / rel;
        J d;
        Stats local;
        if (rel.extension() == ".json") {
          compare_json(read(pa), read(pb), dur, b, "", &local, &d);
          d["statistics"] = local.json();
        } else if (rel.extension() == ".md")
          d = compare_md(pa, pb, &local);
        else if (rel.extension() == ".npz")
          d = J{{"arrays", compare_npz(pa, pb, &local)}};
        else
          need(bytes(pa) == bytes(pb), "bytes differ");
        detail["artifacts"][rel.generic_string()] = d;
        stats.merge(local);
      } catch (const std::exception &e) {
        fail(rel.string() + ": " + e.what());
      }
    };
    if (b) {
      auto fa = files(a / name), fb = files(n / name);
      if (fa != fb)
        fail("artifact inventory mismatch");
      if (fa.empty() && name != "certified-compare")
        fail("empty artifact inventory");
      for (auto &f : fa) {
        std::vector<std::string> dur;
        if (starts(f, "rows/") || f.ends_with("/eval.json"))
          dur = {"/eval_s"};
        else if (f.ends_with("timings.json"))
          dur = {"/[^/]+/load_s", "/[^/]+/extract_s", "/[^/]+/score_s/[^/]+"};
        artifact(std::filesystem::path(name) / f, dur);
      }
    } else if (starts(name, "locomotion")) {
      artifact(std::filesystem::path(name) / "eval.json", {"/eval_s"});
      artifact(std::filesystem::path(name) / "eval.md", {});
    } else if (name == "compare" || name == "objective") {
      artifact(name + ".json", {});
      artifact(name + ".md", {});
    } else if (name != "certified-compare") {
      std::set<std::string> fa, fb;
      for (auto &s : files(a / name))
        if (std::filesystem::path(s).extension() == ".npz")
          fa.insert(s);
      for (auto &s : files(n / name))
        if (std::filesystem::path(s).extension() == ".npz")
          fb.insert(s);
      if (fa.empty() || fa != fb)
        fail("empty/different certified NPZ inventory");
      for (auto &s : fa)
        artifact(std::filesystem::path(name) / s, {});
      artifact(std::filesystem::path(name) / "timings.json",
               {"/[^/]+/load_s", "/[^/]+/extract_s", "/[^/]+/score_s/[^/]+"});
    }
    if (name == "certified-compare")
      try {
        compare_log(a / (name + ".log"), n / (name + ".log"));
      } catch (const std::exception &e) {
        fail(e.what());
      }
    detail["statistics"] = stats.json();
    total.merge(stats);
    detail["status"] = detail["failures"].empty() ? "pass" : "fail";
    if (!detail["failures"].empty())
      report["failures"][name] = detail["failures"];
    else
      report["passed"].push_back(name);
    report["cases"][name] = detail;
  }
  report["statistics"] = total.json();
  report["policy"] = "Exact schema, NPZ dtype/shape/nonfinite masks, gate "
                     "verdicts and Markdown nonnumeric structure; atol=1e-4, "
                     "rtol=0. Only fresh wall durations excluded.";
  write(base / "comparison.json", report);
  need(report["failures"].empty(),
       "parity failed; see " + (base / "comparison.json").string());
}
inline int parity_main(int argc, char **argv, bool b) {
  try {
    need(argc > 1, "action required: prepare, compare, run native, "
                   "verify-native, self-test");
    std::string action = argv[1], side;
    std::filesystem::path base = workspace / "htmr-full-closure" /
                    (b ? "batch2b-eval-parity" : "batch2a-eval-parity"),
             binary;
    double timeout = 300, total = b ? 1800 : 600;
    std::vector<std::string> selected;
    for (int i = 2; i < argc; ++i) {
      std::string k = argv[i];
      if (k == "native" || k == "python") {
        side = k;
        continue;
      }
      need(i + 1 < argc, "missing option value");
      std::string v = argv[++i];
      if (k == "--base")
        base = std::filesystem::absolute(v);
      else if (k == "--binary")
        binary = std::filesystem::absolute(v);
      else if (k == "--timeout")
        timeout = std::stod(v);
      else if (k == "--total-timeout")
        total = std::stod(v);
      else if (k == "--case")
        selected.push_back(v);
      else
        throw std::runtime_error("unknown option: " + k);
    }
    need(std::isfinite(timeout) && timeout > 0 && std::isfinite(total) &&
             total > 0,
         "positive finite timeouts required");
    if (action == "self-test") {
      self_test(b);
      return 0;
    }
    auto all = b ? cases_b : cases_a;
    for (auto &c : selected)
      need(std::find(all.begin(), all.end(), c) != all.end(),
           "unknown case: " + c);
    if (action == "verify-native")
      need(!binary.empty() && selected.empty() && side.empty(),
           "verify-native requires --binary and all cases");
    if (selected.empty())
      selected = all;
    Lock lock(base);
    prepare_checks(base, b);
    if (action == "prepare") {
      std::cout << "Frozen original fixture integrity and preparation checks "
                   "passed\n";
      return 0;
    }
    if (action == "compare") {
      compare_cases(base, b, selected);
      return 0;
    }
    need(action == "run" || action == "verify-native", "unknown action");
    need(!binary.empty(), "--binary required");
    need(action != "run" || side == "native",
         "reference generation is offline: use frozen original fixtures; run "
         "requires native");
    deadline = std::chrono::steady_clock::now() +
               std::chrono::milliseconds(static_cast<long long>(total * 1000));
    std::filesystem::remove(base / "comparison.json");
    std::string error;
    try {
      run_cases(base, b, selected, binary, timeout);
    } catch (const std::exception &e) {
      error = e.what();
    }
    if (action == "verify-native")
      compare_cases(base, b, selected);
    need(error.empty(), error);
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
} // namespace eval_test
