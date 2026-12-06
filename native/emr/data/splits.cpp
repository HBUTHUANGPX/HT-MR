#include "splits.hpp"
#include "roots.hpp"
#include "umr/legacy_random.hpp"
#include <algorithm>
#include <bit>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <regex>
#include <sstream>
namespace htmr::emr::data {
namespace {
using J = nlohmann::ordered_json;
namespace fs = std::filesystem;
std::vector<std::vector<std::string>> csv(std::istream &f) {
  std::vector<std::vector<std::string>> rows;
  std::vector<std::string> row;
  std::string value;
  bool quote = false;
  for (char c; f.get(c);) {
    if (c == '"') {
      if (quote && f.peek() == '"') {
        f.get();
        value += '"';
      } else
        quote = !quote;
    } else if (c == ',' && !quote) {
      row.push_back(value);
      value.clear();
    } else if ((c == '\n' || c == '\r') && !quote) {
      if (c == '\r' && f.peek() == '\n')
        f.get();
      row.push_back(value);
      value.clear();
      rows.push_back(row);
      row.clear();
    } else
      value += c;
  }
  if (!value.empty() || !row.empty()) {
    row.push_back(value);
    rows.push_back(row);
  }
  return rows;
}
void save(const fs::path &p, const J &j) {
  std::ofstream f(p);
  if (!f)
    throw std::runtime_error("cannot write " + p.string());
  f << j.dump(1) << '\n';
  if (!f)
    throw std::runtime_error("write failed");
}
} // namespace
int splits_main(int argc, char **argv) {
  auto rr = roots();
  fs::path metadata = rr.raw / "bones_seed/metadata/seed_metadata_v004.csv",
           converted = rr.datasets / "bones_seed_soma",
           outdir = rr.config / "benchmarks";
  long long target = 264705, seed = 20261113;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string k = argv[i], v;
      auto eq = k.find('=');
      if (eq != k.npos) {
        v = k.substr(eq + 1);
        k.resize(eq);
      } else if (k == "--help" || k == "-h") {
        std::cout << "BONES-SEED splits: --metadata PATH --converted PATH "
                     "--target-frames 264705 --seed 20261113\n"
                     "  --out-dir PATH (default: config registry / benchmarks)\n";
        return 0;
      } else {
        if (i + 1 == argc || std::string(argv[i + 1]).starts_with("--") ||
            std::string(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + k);
        v = argv[++i];
      }
      if (k == "--out-dir")
        outdir = v;
      else if (k == "--metadata")
        metadata = v;
      else if (k == "--converted")
        converted = v;
      else if (k == "--target-frames" || k == "--seed") {
        size_t n;
        auto x = std::stoll(v, &n);
        if (n != v.size())
          throw std::invalid_argument("invalid integer");
        (k == "--seed" ? seed : target) = x;
      } else
        throw std::invalid_argument("unknown option " + k);
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
  try {
    std::ifstream f(metadata);
    if (!f)
      throw std::runtime_error("cannot open metadata");
    auto table = csv(f);
    if (table.empty())
      throw std::runtime_error("empty metadata");
    std::map<std::string, J> rows;
    for (size_t i = 1; i < table.size(); ++i) {
      J r = J::object();
      for (size_t k = 0; k < table[0].size(); ++k)
        r[table[0][k]] = k < table[i].size() ? table[i][k] : "";
      rows[r.at("move_name").get<std::string>()] = r;
    }
    J conv = J::object();
    std::vector<fs::path> files;
    if (fs::is_directory(converted))
      for (auto &p : fs::directory_iterator(converted))
        if (p.path().filename().string().starts_with("conversion_summary") &&
            p.path().extension() == ".json")
          files.push_back(p.path());
    std::sort(files.begin(), files.end());
    for (auto &p : files) {
      std::ifstream in(p);
      J x;
      in >> x;
      conv.update(x.at("moves"));
    }
    std::vector<std::string> missing, failed;
    for (auto &[m, r] : rows)
      if (!conv.contains(m))
        missing.push_back(m);
    for (auto it = conv.begin(); it != conv.end(); ++it)
      if (it.value().contains("error"))
        failed.push_back(it.key());
    if (!missing.empty() || !failed.empty())
      throw std::runtime_error(std::to_string(missing.size()) +
                               " moves not converted, " +
                               std::to_string(failed.size()) + " failed");
    std::vector<std::pair<std::string, std::regex>> rules = {
        {"content_props",
         std::regex(
             R"(\b\d+cm box\b|ladder|stairs|chair|bench|sunbed|safety pad|foam pad|horizontal bar|railing)",
             std::regex::icase)},
        {"content_type_of_movement",
         std::regex("climb|vault|flying down", std::regex::icase)},
        {"content_body_position",
         std::regex("on ladder|on a box|sitting on chair|sitting on box",
                    std::regex::icase)}};
    J removed = J::object();
    std::map<std::string, int> byrule;
    std::vector<std::string> kept;
    long long frames = 0;
    for (auto &[m, r] : rows) {
      std::vector<std::string> why;
      for (auto &[col, rx] : rules) {
        auto s = r.at(col).get<std::string>();
        if (std::regex_search(s, rx)) {
          why.push_back(col.substr(8) + ": " + s);
          ++byrule[col.substr(8)];
        }
      }
      auto elevated = conv.at(m).at("elevated_frames").get<long long>();
      if (elevated) {
        why.push_back("elevated: " + std::to_string(elevated) + " frames");
        ++byrule["elevated"];
      }
      if (why.empty()) {
        kept.push_back(m);
        frames += conv.at(m).at("frames").get<long long>();
      } else
        removed[m] = why;
    }
    J flat = {{"dataset", "bones_seed"},
              {"role", "full"},
              {"fps", 30},
              {"source", "soma_uniform BVH, metadata v004"},
              {"description",
               "BONES-SEED moves a flat-floor retargeter can follow: every "
               "move of the metadata except removed_clips, where the performer "
               "stands, sits or lands on something above the floor "
               "(scripts/data/locomotion/bones_seed_splits.py states the "
               "rules). Mirrored copies (_M) are kept."},
              {"num_clips", kept.size()},
              {"num_frames", frames},
              {"num_removed", removed.size()},
              {"removed_by_rule", byrule},
              {"removed_clips", removed}};
    fs::path configs = outdir;
    fs::create_directories(configs);
    save(configs / "bones_seed_flat.json", flat);
    std::map<std::string, std::vector<std::string>> cats;
    long long total = 0;
    for (auto &m : kept)
      if (rows[m].at("is_mirror") != "True") {
        cats[rows[m].at("category").get<std::string>()].push_back(m);
        total += conv[m]["frames"].get<long long>();
      }
    uint64_t magnitude = seed < 0 ? uint64_t(-(seed + 1)) + 1 : uint64_t(seed);
    umr::LegacyRandom rng(magnitude, true);
    std::vector<std::string> bench;
    for (auto &[cat, ms] : cats) {
      for (size_t i = ms.size(); i > 1; --i) {
        unsigned bits = std::bit_width(i);
        uint32_t j;
        do {
          j = rng.next32() >> (32 - bits);
        } while (j >= i);
        std::swap(ms[i - 1], ms[j]);
      }
      long long cf = 0;
      for (auto &m : ms)
        cf += conv[m]["frames"].get<long long>();
      double quota = double(target) * cf / total;
      long long got = 0;
      for (auto &m : ms) {
        if (got >= quota)
          break;
        bench.push_back(m);
        got += conv[m]["frames"].get<long long>();
      }
    }
    std::sort(bench.begin(), bench.end());
    J categories = J::object();
    long long bf = 0;
    for (auto &m : bench) {
      auto c = rows[m]["category"].get<std::string>();
      if (!categories.contains(c))
        categories[c] = {{"clips", 0}, {"frames", 0}};
      categories[c]["clips"] = categories[c]["clips"].get<int>() + 1;
      auto n = conv[m]["frames"].get<long long>();
      categories[c]["frames"] = categories[c]["frames"].get<long long>() + n;
      bf += n;
    }
    J out = {
        {"dataset", "bones_seed"},
        {"role", "test"},
        {"fps", 30},
        {"source", "soma_uniform BVH, metadata v004"},
        {"description",
         std::to_string(bench.size()) +
             " BONES-SEED moves for comparing EMR with the baselines: from "
             "bones_seed_flat without the mirrored copies, stratified by "
             "metadata category in proportion to its frames, about " +
             std::to_string(target) +
             " frames at 30 fps (the size of LAFAN1 Unitree-40), seed " +
             std::to_string(seed) + "."},
        {"num_clips", bench.size()},
        {"num_frames", bf},
        {"categories", categories},
        {"clips", bench}};
    save(configs /
             ("bones_seed_bench" + std::to_string(bench.size()) + ".json"),
         out);
    std::cout << "flat: " << kept.size() << " moves, " << frames
              << " frames; removed " << removed.size()
              << "\nbench: " << bench.size() << " moves, " << bf << " frames\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
