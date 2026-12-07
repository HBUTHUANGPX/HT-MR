#include "fit_thumb_map.hpp"
#include "emr/dexterous/bench_options.hpp"
#include "emr/dexterous/bench_thumb.hpp"
#include "emr/dexterous/hand_labels.hpp"
#include "emr/hoi/grab_input.hpp"
#include "emr/human/numeric.hpp"
#include "umr/pickle.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <iostream>
#include <regex>
#include <tuple>

namespace htmr::emr::setup {
namespace {
namespace fs = std::filesystem;
using J = umr::Value;
using namespace dexterous;
struct Options {
  BenchOptions base;
  std::vector<std::string> subjects{"s1"},
      exclude{"s1/banana_eat_1.npz", "s1/cup_pour_1.npz", "s1/mug_lift.npz"},
      manifests;
  bool default_manifest = true, synthetic = false, help = false;
};
Options parse(int argc, char **argv) {
  Options a;
  a.base.values["--dataset"] = "grab";
  a.base.values["--robot"] = "sharpa_wave";
  const std::set<std::string> single{
      "--grab-root", "--mano-dir",      "--num-clips", "--frames-per-clip",
      "--heldout",   "--min-contact-s", "--fps",       "--hand-template",
      "--robot",     "--out",           "--ridge"};
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], attached;
    auto eq = key.find('=');
    bool has = eq != std::string::npos;
    if (has) {
      attached = key.substr(eq + 1);
      key.resize(eq);
    }
    if (key == "--help" || key == "-h") {
      if (has)
        throw std::invalid_argument(key + " takes no value");
      a.help = true;
      return a;
    }
    if (key == "--synthetic") {
      if (has)
        throw std::invalid_argument(key + " takes no value");
      a.synthetic = true;
      continue;
    }
    std::vector<std::string> *list = nullptr;
    if (key == "--subjects")
      list = &a.subjects;
    if (key == "--exclude")
      list = &a.exclude;
    if (key == "--exclude-manifest") {
      list = &a.manifests;
      a.default_manifest = false;
    }
    if (list) {
      list->clear();
      if (has)
        list->push_back(attached);
      else
        while (i + 1 < argc && !std::string(argv[i + 1]).starts_with("-"))
          list->push_back(argv[++i]);
      if (key == "--subjects" && list->empty())
        throw std::invalid_argument("--subjects requires at least one value");
      continue;
    }
    if (!single.contains(key))
      throw std::invalid_argument("unknown option: " + key);
    if (!has) {
      if (i + 1 == argc || (std::string(argv[i + 1]).starts_with("--") ||
                            std::string(argv[i + 1]) == "-h"))
        throw std::invalid_argument("missing value for " + key);
      attached = argv[++i];
    }
    a.base.values[key] = attached;
  }
  if (a.base.integer("--num-clips", 20) < 1 ||
      a.base.integer("--frames-per-clip", 36) < 1)
    throw std::invalid_argument("clip/frame counts must be positive");
  (void)a.base.integer("--heldout", 4);
  (void)a.base.number("--min-contact-s", 1);
  if (a.base.number("--fps", 30) <= 0 || a.base.number("--ridge", 1e-6) < 0)
    throw std::invalid_argument(
        "fps must be positive; contact duration and ridge must be nonnegative");
  auto t = a.base.get("--hand-template", "auto");
  if (t != "auto" && t != "subject" && t != "mean")
    throw std::invalid_argument("invalid --hand-template: " + t);
  return a;
}
std::string relative_sequence(fs::path p, const fs::path &root) {
  if (p.extension() != ".npz")
    p += ".npz";
  if (p.is_absolute())
    p = fs::weakly_canonical(p).lexically_relative(fs::weakly_canonical(root));
  for (const auto &part : p)
    if (part == "..")
      throw std::invalid_argument("sequence leaves GRAB root");
  return p.lexically_normal().generic_string();
}
const umr::Array &field(const umr::Cache &c, const std::string &key) {
  for (const auto &[k, v] : c)
    if (k == key)
      return v;
  throw std::invalid_argument("missing GRAB " + key);
}
std::pair<std::string, double> stats(const fs::path &path) {
  auto c = umr::load_cache_fields(path, {"contact", "obj_name", "framerate"});
  const auto &a = field(c, "contact");
  auto dict = umr::decode_pickle({a.data, a.data + a.nbytes});
  if (dict->items.size() == 1)
    dict = dict->items[0];
  auto object = dict->find("object");
  if (!object || !object->array)
    throw std::invalid_argument("missing GRAB contact.object");
  auto labels = umr::contiguous_array(*object->array);
  if (labels.shape.size() != 2)
    throw std::invalid_argument("GRAB contact.object must be a matrix");
  size_t T = labels.shape[0], N = labels.shape[1], count = 0;
  for (size_t t = 0; t < T; ++t) {
    bool contact = false;
    for (size_t n = 0; n < N; ++n) {
      double v =
          detail::numeric_value(labels, labels.fortran ? t + T * n : t * N + n);
      contact |= v == 22 || (v >= 41 && v <= 55);
    }
    count += contact;
  }
  double fps = 120;
  std::string name;
  for (const auto &[k, v] : c) {
    if (k == "framerate")
      fps = detail::numeric_value(umr::contiguous_array(v), 0);
    if (k == "obj_name")
      name = umr::unicode_scalar_text(v);
  }
  if (!std::isfinite(fps) || fps <= 0)
    throw std::invalid_argument("invalid GRAB framerate");
  return {name, count / fps};
}
std::vector<std::string> select(const Options &a, const BenchPaths &p) {
  std::set<std::string> excluded;
  for (const auto &s : a.exclude)
    excluded.insert(relative_sequence(s, p.root));
  for (const auto &path : a.manifests) {
    auto manifest = read_bench_json(p.resolve(path));
    auto seq = manifest.find("sequences");
    if (!seq || seq->kind != J::Kind::Array)
      throw std::invalid_argument("manifest needs sequences array");
    for (const auto &s : seq->items) {
      if (s.kind != J::Kind::String)
        throw std::invalid_argument("manifest sequence must be a string");
      excluded.insert(s.text);
    }
  }
  std::vector<std::string> candidates;
  std::regex subject("s[0-9]+");
  for (const auto &sub : fs::directory_iterator(p.root))
    if (sub.is_directory() &&
        std::regex_match(sub.path().filename().string(), subject)) {
      auto sn = sub.path().filename().string();
      if (std::find(a.subjects.begin(), a.subjects.end(), sn) ==
          a.subjects.end())
        continue;
      for (const auto &file : fs::directory_iterator(sub.path()))
        if (file.is_regular_file() && file.path().extension() == ".npz") {
          auto name = sn + "/" + file.path().filename().string();
          if (!excluded.contains(name))
            candidates.push_back(name);
        }
    }
  std::sort(candidates.begin(), candidates.end());
  std::map<std::string, std::vector<std::string>> groups;
  for (const auto &name : candidates) {
    auto [object, seconds] = stats(p.root / name);
    if (seconds >= a.base.number("--min-contact-s", 1))
      groups[object].push_back(name);
  }
  std::vector<std::tuple<size_t, std::string, std::string>> ranked;
  for (auto &[object, group] : groups) {
    std::sort(group.begin(), group.end(), [](const auto &x, const auto &y) {
      return bench_sha1(x) < bench_sha1(y);
    });
    for (size_t i = 0; i < group.size(); ++i)
      ranked.emplace_back(i, bench_sha1(group[i]), group[i]);
  }
  std::sort(ranked.begin(), ranked.end());
  size_t count = a.base.integer("--num-clips", 20);
  if (ranked.size() < count)
    throw std::invalid_argument("only " + std::to_string(ranked.size()) +
                                " eligible clips outside the evaluation sets");
  std::vector<std::string> out;
  for (size_t i = 0; i < count; ++i)
    out.push_back(std::get<2>(ranked[i]));
  return out;
}
} // namespace
int fit_thumb_map_main(int argc, char **argv) {
  Options a;
  try {
    a = parse(argc, argv);
  } catch (const std::exception &e) {
    std::cerr << "fit-thumb-map: " << e.what() << '\n';
    return 2;
  }
  try {
    if (a.help) {
      std::cout << "Fit Eq. 8 thumb affine map from recorded GRAB hands.\n"
                   "  --grab-root PATH --mano-dir PATH --subjects SUBJECT "
                   "[SUBJECT ...]\n"
                   "  --exclude-manifest [PATH ...] --exclude [CLIP ...]\n"
                   "  --num-clips 20 --frames-per-clip 36 --heldout 4\n"
                   "  --min-contact-s 1 --fps 30 --hand-template "
                   "{auto,subject,mean}\n"
                   "  --robot sharpa_wave --out PATH\n"
                   "Native extensions: --synthetic (full default "
                   "episodes+sweeps fit), --ridge 1e-6\n";
      return 0;
    }
    BenchPaths p(a.base);
    if (a.default_manifest)
      a.manifests = {(p.roots.config / "datasets/grab_manifest.json").string()};
    if (a.base.has("--grab-root"))
      p.root = fs::absolute(a.base.get("--grab-root"));
    if (a.base.has("--mano-dir"))
      p.mano = fs::absolute(a.base.get("--mano-dir"));
    fs::path robot = a.base.get("--robot");
    auto config = robot.extension() == ".json"
                      ? fs::absolute(robot)
                      : p.roots.config / "robots" / (robot.string() + ".json");
    auto spec = load_hand_robot_spec(config, p.roots.assets);
    ThumbMapFit fitted;
    if (a.synthetic)
      fitted = fit_default_thumb_map(spec, a.base.number("--ridge", 1e-6));
    else {
      auto chosen = select(a, p);
      std::vector<NativeHumanHandInput> hands;
      hoi::GrabInputOptions options;
      options.fps = a.base.number("--fps", 30);
      options.load_body = false;
      options.load_table = false;
      options.hand_side = 0;
      options.crop = "contact";
      options.contact_hands = "right";
      auto ht = a.base.get("--hand-template", "auto");
      options.hand_template = ht == "mean"      ? hoi::HandTemplate::Mean
                              : ht == "subject" ? hoi::HandTemplate::Subject
                                                : hoi::HandTemplate::Auto;
      for (const auto &s : chosen) {
        auto raw = hoi::load_grab_hoi_input(s, p.root, {}, p.mano, options);
        hands.push_back(
            mano_hand_input(raw.hands[0], raw.rest_hands[0], options.fps));
        std::cout << "  " << s << ": " << hands.back().motion.num_frames()
                  << " frames\n"
                  << std::flush;
      }
      J meta = J::object();
      meta.set("source", J::string("grab"));
      meta.set("subjects", bench_strings(a.subjects));
      meta.set("fps", J::floating(options.fps));
      meta.set("crop", J::string("contact"));
      meta.set("hand_template", J::string(ht));
      std::vector<std::string> manifests;
      for (const auto &s : a.manifests)
        manifests.push_back(p.show(p.resolve(s)));
      meta.set("excluded_manifests", bench_strings(manifests));
      auto excluded = a.exclude;
      std::sort(excluded.begin(), excluded.end());
      excluded.erase(std::unique(excluded.begin(), excluded.end()),
                     excluded.end());
      meta.set("excluded_clips", bench_strings(excluded));
      meta.set(
          "selection",
          J::string("datasets.grab.select_clips on the remaining sequences"));
      fitted = fit_thumb_map_on_hands(
          spec, hands, chosen, a.base.integer("--frames-per-clip", 36),
          a.base.integer("--heldout", 4), a.base.number("--ridge", 1e-6), meta);
    }
    auto out = a.base.has("--out")
                   ? p.resolve(a.base.get("--out"))
                   : p.roots.cache / "thumb_maps" /
                         (a.base.get("--robot") +
                          (a.synthetic ? "_synthetic" : "_grab_s1") + ".json");
    out = save_thumb_map(fitted, out);
    std::cout << "train frames " << fitted.meta.find("num_frames")->text
              << ", train error deg "
              << fitted.meta.find("train_error_deg")->json() << '\n';
    if (auto error = fitted.meta.find("heldout_error_deg"))
      std::cout << "held-out error deg " << error->json() << '\n';
    std::cout << "wrote " << p.show(out) << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "fit-thumb-map: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::setup
