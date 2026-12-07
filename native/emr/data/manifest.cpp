#include "manifest.hpp"
#include "emr/human/numeric.hpp"
#include "roots.hpp"
#include "umr/pickle.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <openssl/sha.h>
#include <regex>
#include <set>
namespace htmr::emr::data {
namespace {
namespace fs = std::filesystem;
using J = nlohmann::ordered_json;
J read(const fs::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::runtime_error("cannot read " + p.string());
  J j;
  f >> j;
  return j;
}
std::string hash(const std::string &s) {
  unsigned char b[20];
  SHA1(reinterpret_cast<const unsigned char *>(s.data()), s.size(), b);
  std::ostringstream o;
  for (auto c : b)
    o << std::hex << std::setw(2) << std::setfill('0') << int(c);
  return o.str();
}
std::vector<std::optional<std::pair<int, int>>> ranges(const std::string &s) {
  std::regex r(R"(None|[\[(]\s*(-?\d+)\s*,\s*(-?\d+)\s*[\])])");
  std::vector<std::optional<std::pair<int, int>>> out;
  for (auto i = std::sregex_iterator(s.begin(), s.end(), r);
       i != std::sregex_iterator(); ++i) {
    if (i->str() == "None")
      out.push_back({});
    else
      out.push_back(std::pair{std::stoi((*i)[1]), std::stoi((*i)[2])});
  }
  if (out.size() != 2)
    throw std::runtime_error("invalid primitive ranges: " + s);
  return out;
}
long long integer(const umr::Pickle &p) {
  if (!p)
    throw std::runtime_error("missing annotation integer");
  if (p->array)
    return detail::numeric_value(umr::contiguous_array(*p->array));
  return p->integer;
}
umr::Pickle key(const umr::Pickle &p, const std::string &s) {
  if (!p)
    throw std::runtime_error("missing annotation dict");
  auto v = p->find(s);
  if (!v)
    throw std::runtime_error("missing annotation " + s);
  return v;
}
bool annotated(const fs::path &root, const J &c, double pad) {
  auto a = umr::read_pickle(root / "anno_preview" /
                            (c["sequence"].get<std::string>() + ".pkl"));
  auto mocap = key(a, "mocap_frame_id_list");
  int first, last;
  if (mocap->array) {
    auto x = umr::contiguous_array(*mocap->array);
    first = detail::numeric_value(x, 0);
    last = detail::numeric_value(x, x.nbytes / x.itemsize - 1);
  } else {
    first = integer(mocap->items.at(0));
    last = integer(mocap->items.back());
  }
  int padding = std::nearbyint(pad * 120),
      lo = std::max(first, c["start"].get<int>() - padding),
      hi = std::min(last + 1, c["stop"].get<int>() + padding);
  auto tr = key(a, "obj_transf")->find(c["object"].get<std::string>()),
       mano = key(a, "raw_mano");
  std::set<long long> hand_frames, object_frames;
  for (const auto &[k, v] : mano->entries)
    hand_frames.insert(integer(k));
  if (tr)
    for (const auto &[k, v] : tr->entries)
      object_frames.insert(integer(k));
  for (int f = lo; f < hi; ++f)
    if (!hand_frames.contains(f) || !object_frames.contains(f))
      return false;
  return true;
}
} // namespace
int manifest_main(int argc, char **argv) {
  std::string rootarg, outarg;
  std::vector<int> counts{16, 16, 8};
  double min = 2, max = 12, mb = 100, pad = .5;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string k = argv[i], v;
      auto eq = k.find('=');
      if (eq != k.npos) {
        v = k.substr(eq + 1);
        k.resize(eq);
      } else if (k == "--help" || k == "-h") {
        std::cout << "OakInk2 manifest: --root DIR --out JSON --counts RH LH "
                     "BH --min-s 2 --max-s 12 --max-anno-mb 100 --pad-s .5\n";
        return 0;
      } else {
        if (i + 1 == argc || std::string(argv[i + 1]).starts_with("--") ||
            std::string(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + k);
        v = argv[++i];
      }
      if (k == "--counts") {
        size_t consumed;
        counts[0] = std::stoi(v, &consumed);
        if (consumed != v.size())
          throw std::invalid_argument("invalid --counts integer");
        for (int j = 1; j < 3; ++j) {
          if (i + 1 == argc)
            throw std::invalid_argument("--counts needs 3 values");
          std::string next = argv[++i];
          counts[j] = std::stoi(next, &consumed);
          if (consumed != next.size())
            throw std::invalid_argument("invalid --counts integer");
        }
      } else if (k == "--root")
        rootarg = v;
      else if (k == "--out")
        outarg = v;
      else {
        size_t n;
        double d = std::stod(v, &n);
        if (n != v.size())
          throw std::invalid_argument("invalid float");
        if (k == "--min-s")
          min = d;
        else if (k == "--max-s")
          max = d;
        else if (k == "--max-anno-mb")
          mb = d;
        else if (k == "--pad-s")
          pad = d;
        else
          throw std::invalid_argument("unknown option " + k);
      }
    }
    if (outarg.empty())
      throw std::invalid_argument("--out required");
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
  try {
    auto r = roots();
    fs::path root = rootarg.empty()
                        ? (std::getenv("EMR_OAKINK2_DIR")
                               ? fs::path(std::getenv("EMR_OAKINK2_DIR"))
                               : r.data / "raw_datasets/dexterous/oakink2")
                        : fs::path(rootarg);
    if (!fs::is_directory(root))
      throw std::runtime_error("OakInk2 directory not found");
    J desc = J::object();
    for (auto d : {"object_raw", "object_repair"})
      if (fs::is_regular_file(root / d / "obj_desc.json"))
        desc.update(read(root / d / "obj_desc.json"));
    std::vector<std::string> modes{"rh_main", "lh_main", "bh_main"};
    std::map<std::string, std::vector<J>> cand, picked;
    std::vector<fs::path> files;
    auto dir = root / "program/program_info";
    if (fs::is_directory(dir))
      for (auto &p : fs::directory_iterator(dir))
        if (p.path().extension() == ".json")
          files.push_back(p.path());
    std::sort(files.begin(), files.end());
    for (auto &f : files) {
      auto seq = f.stem().string();
      auto anno = root / "anno_preview" / (seq + ".pkl");
      if (!fs::is_regular_file(anno) || double(fs::file_size(anno)) > mb * 1e6)
        continue;
      auto info = read(f);
      for (auto it = info.begin(); it != info.end(); ++it) {
        auto p = it.value();
        auto mode = p.at("interaction_mode").get<std::string>();
        if (std::find(modes.begin(), modes.end(), mode) == modes.end())
          continue;
        auto rr = ranges(it.key());
        J lh = p.value("obj_list_lh", J::array()),
          rh = p.value("obj_list_rh", J::array());
        if (lh.is_null())
          lh = J::array();
        if (rh.is_null())
          rh = J::array();
        auto objs = mode == "rh_main"   ? rh
                    : mode == "lh_main" ? lh
                    : rh == lh          ? rh
                                        : J::array();
        if (objs.size() != 1)
          continue;
        std::vector<int> which = mode == "rh_main"   ? std::vector<int>{1}
                                 : mode == "lh_main" ? std::vector<int>{0}
                                                     : std::vector<int>{0, 1};
        int start = INT_MAX, stop = INT_MIN;
        bool valid = true;
        for (int k : which) {
          if (!rr[k]) {
            valid = false;
            break;
          }
          start = std::min(start, rr[k]->first);
          stop = std::max(stop, rr[k]->second);
        }
        if (!valid)
          continue;
        double seconds = double(stop - start) / 120;
        if (!(min <= seconds && seconds <= max))
          continue;
        auto obj = objs[0].get<std::string>();
        if (!fs::is_regular_file(root / "object_repair/align_ds" / obj /
                                 "model.obj") &&
            !fs::is_regular_file(root / "object_raw/align_ds" / obj /
                                 "model.obj"))
          continue;
        J sides = mode == "rh_main"   ? J::array({"right"})
                  : mode == "lh_main" ? J::array({"left"})
                                      : J::array({"right", "left"});
        cand[mode].push_back(
            {{"sequence", seq},
             {"start", start},
             {"stop", stop},
             {"seconds",
              [&] {
                std::ostringstream rounded;
                rounded << std::fixed << std::setprecision(3) << seconds;
                return std::stod(rounded.str());
              }()},
             {"primitive", p.at("primitive")},
             {"mode", mode},
             {"object", obj},
             {"sides", sides},
             {"order", hash(seq + ":" + std::to_string(start))}});
      }
    }
    std::set<std::string> used;
    for (size_t i = 0; i < 3; ++i) {
      auto mode = modes[i];
      auto cs = cand[mode];
      std::stable_sort(cs.begin(), cs.end(), [](auto &a, auto &b) {
        return a["order"] < b["order"];
      });
      std::map<std::string, std::vector<J>> by;
      for (auto &c : cs)
        by[c["primitive"].template get<std::string>()].push_back(c);
      std::set<std::string> objects;
      bool any = true;
      while (int(picked[mode].size()) < counts[i] && any) {
        any = false;
        for (auto &[prim, list] : by) {
          if (int(picked[mode].size()) >= counts[i])
            break;
          while (!list.empty()) {
            any = true;
            auto c = list.front();
            list.erase(list.begin());
            auto seq = c["sequence"].get<std::string>(),
                 obj = c["object"].get<std::string>();
            if (used.contains(seq) || objects.contains(obj) ||
                !annotated(root, c, pad))
              continue;
            used.insert(seq);
            objects.insert(obj);
            picked[mode].push_back(c);
            break;
          }
        }
      }
      std::cout << mode << ": " << picked[mode].size() << " of " << counts[i]
                << " (" << cs.size() << " candidates)\n";
    }
    J clips = J::array();
    size_t n = 0;
    for (auto &[k, v] : picked)
      n = std::max(n, v.size());
    int hands = 0;
    double seconds = 0;
    for (size_t k = 0; k < n; ++k)
      for (auto &mode : modes)
        if (k < picked[mode].size()) {
          auto c = picked[mode][k];
          c.erase("order");
          auto seq = c["sequence"].get<std::string>();
          auto scene = seq.substr(0, seq.find("++"));
          for (auto [from, to] :
               std::vector<std::pair<std::string, std::string>>{{"scene_", "s"},
                                                                {"__", "_"}}) {
            size_t pos = 0;
            while ((pos = scene.find(from, pos)) != scene.npos) {
              scene.replace(pos, from.size(), to);
              pos += to.size();
            }
          }
          std::vector<std::string> parts;
          size_t at = 0, pos;
          while ((pos = seq.find("__", at)) != seq.npos) {
            parts.push_back(seq.substr(at, pos - at));
            at = pos + 2;
          }
          parts.push_back(seq.substr(at));
          if (parts.size() < 2)
            throw std::runtime_error("sequence lacks id components");
          J out = {{"id", scene + "_" + parts[parts.size() - 2].substr(0, 8) +
                              "_" + std::to_string(c["start"].get<int>()) +
                              "_" + c["primitive"].get<std::string>()}};
          out.update(c);
          auto obj = c["object"].get<std::string>();
          out["object_name"] = desc.contains(obj)
                                   ? desc[obj].value("obj_name", J(nullptr))
                                   : J(nullptr);
          hands += c["sides"].size();
          seconds += (c["seconds"].get<double>() + 2 * pad) * c["sides"].size();
          clips.push_back(out);
        }
    std::ostringstream selection;
    selection << "single-object primitives of " << min << '-' << max
              << " s with a mesh (object_repair, else object_raw), annotation "
                 "pickle <= "
              << mb << " MB, every frame of the window +- " << pad
              << " s annotated; " << counts[0] << " rh_main (right hand), "
              << counts[1] << " lh_main (left hand), " << counts[2]
              << " bh_main (both hands, same object); per group round-robin "
                 "over primitive names in sha1(sequence:start) order, one clip "
                 "per sequence, distinct objects per group; groups interleaved";
    J out = {{"dataset", "oakink2"},
             {"root_env", "EMR_OAKINK2_DIR"},
             {"selection", selection.str()},
             {"source_fps", 120.0},
             {"num_clips", clips.size()},
             {"num_hand_clips", hands},
             {"clips", clips}};
    fs::path path = fs::path(outarg).is_absolute() ? fs::path(outarg)
                                                   : r.repository / outarg;
    std::ofstream f(path);
    if (!f)
      throw std::runtime_error("cannot write manifest");
    f << out.dump(1) << '\n';
    if (!f)
      throw std::runtime_error("write failed");
    std::cout << "wrote " << rel(path, r) << ": " << clips.size() << " clips, "
              << hands << " hand clips, " << std::fixed << std::setprecision(0)
              << seconds << " s of hand motion\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
