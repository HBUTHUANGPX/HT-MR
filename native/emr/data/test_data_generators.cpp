#include "cli.hpp"
#include "umr/legacy_random.hpp"
#include <bit>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <numeric>
#include <stdexcept>
#include <vector>
namespace fs = std::filesystem;
using J = nlohmann::ordered_json;
void check(bool ok, const std::string &s) {
  if (!ok)
    throw std::runtime_error(s);
}
void put(const fs::path &p, const std::string &s) {
  fs::create_directories(p.parent_path());
  std::ofstream f(p, std::ios::binary);
  f << s;
  check(bool(f), "fixture write");
}
J read(const fs::path &p) {
  std::ifstream f(p);
  J j;
  f >> j;
  return j;
}
int call(int (*fn)(int, char **), std::vector<std::string> a) {
  std::vector<char *> v;
  for (auto &s : a)
    v.push_back(s.data());
  return fn(v.size(), v.data());
}
struct Temp {
  fs::path p, previous = fs::current_path();
  Temp() {
    std::string s =
        (fs::temp_directory_path() / "emr-data-test-XXXXXX").string();
    std::vector<char> b(s.begin(), s.end());
    b.push_back(0);
    auto q = mkdtemp(b.data());
    check(q, "mkdtemp");
    p = q;
  }
  ~Temp() {
    fs::current_path(previous);
    std::error_code ec;
    fs::remove_all(p, ec);
  }
};
// A protocol-2 annotation fixture without NumPy or Python: two endpoint mocap
// IDs plus integer-keyed hand/object dictionaries covering every frame.
struct Pickler {
  std::string s = "\x80\x02";
  void str(const std::string &v) {
    s += 'X';
    uint32_t n = v.size();
    for (int k = 0; k < 4; ++k)
      s += char(n >> (8 * k));
    s += v;
  }
  void integer(int n) {
    s += 'J';
    for (int k = 0; k < 4; ++k)
      s += char(uint32_t(n) >> (8 * k));
  }
  void frames() {
    s += "}(";
    for (int i = 0; i < 400; ++i) {
      integer(i);
      s += '}';
    }
    s += 'u';
  }
  std::string annotation() {
    s += "}(";
    str("mocap_frame_id_list");
    s += "](";
    integer(0);
    integer(399);
    s += 'e';
    str("raw_mano");
    frames();
    str("obj_transf");
    s += "}(";
    str("object0");
    frames();
    s += "uu.";
    return s;
  }
};
int main() {
  using namespace htmr::emr::data;
  try {
    for (auto fn : {manifest_main, splits_main, noisy_main})
      for (auto flags : std::vector<std::vector<std::string>>{
               {"command", "--unknown"},
               {"command", "--unknown=3"},
               {"command", "--out", "-h", "--unknown"}})
        check(call(fn, flags) == 2, "parser must fail before input IO");
    for (auto [seed, want] : std::vector<std::pair<uint64_t, std::vector<int>>>{
             {20261113, {1, 6, 4, 3, 8, 5, 7, 9, 0, 2}},
             {4294967301ULL, {5, 3, 6, 1, 9, 0, 8, 4, 7, 2}}}) {
      umr::LegacyRandom rng(seed, true);
      std::vector<int> v(10);
      std::iota(v.begin(), v.end(), 0);
      for (size_t i = v.size(); i > 1; --i) {
        unsigned b = std::bit_width(i);
        uint32_t j;
        do {
          j = rng.next32() >> (32 - b);
        } while (j >= i);
        std::swap(v[i - 1], v[j]);
      }
      check(v == want, "CPython shuffle vector");
    }
    Temp t;
    auto metadata = t.p / "metadata.csv", converted = t.p / "converted",
         out = t.p / "splits";
    put(metadata,
        "move_name,content_props,content_type_of_movement,content_body_"
        "position,is_mirror,category\na,ordinary,,,False,A\nb,chair,,,False,"
        "A\nc,ordinary,,,True,B\nd,ordinary,,,False,B\n");
    put(converted / "conversion_summary.json",
        R"({"moves":{"a":{"frames":30,"elevated_frames":0},"b":{"frames":40,"elevated_frames":0},"c":{"frames":50,"elevated_frames":0},"d":{"frames":60,"elevated_frames":0}}})");
    check(call(splits_main,
               {"splits", "--metadata", metadata.string(), "--converted",
                converted.string(), "--out-dir", out.string(),
                "--target-frames", "90", "--seed", "-4294967301"}) == 0,
          "splits fixture");
    auto flat = read(out / "bones_seed_flat.json"),
         bench = read(out / "bones_seed_bench2.json");
    check(flat["num_clips"] == 3 && flat["num_frames"] == 140 &&
              flat["removed_clips"] == J({{"b", {"props: chair"}}}),
          "flat filter/mirror counts");
    check(bench["clips"] == J::array({"a", "d"}) && bench["num_frames"] == 90 &&
              bench["categories"]["A"]["clips"] == 1 &&
              bench["categories"]["B"]["frames"] == 60,
          "stratification excludes mirrors");
    auto root = t.p / "oakink";
    std::string seq = "scene_01++foo__abcdefgh123__tail";
    put(root / "program/program_info" / (seq + ".json"),
        R"JSON({"(None, (20, 300))":{
      "interaction_mode" : "rh_main",
                           "obj_list_lh" : [],
                                           "obj_list_rh" : ["object0"],
                                                           "primitive" : "grasp"}
  })JSON");
    put(root / "anno_preview" / (seq + ".pkl"), Pickler().annotation());
    put(root / "object_raw/align_ds/object0/model.obj", "v 0 0 0\n");
    put(root / "object_raw/obj_desc.json",
        R"({"object0":{"obj_name":"fixture object"}})");
    auto manifest = t.p / "manifest.json";
    check(call(manifest_main, {"manifest", "--root", root.string(), "--out",
                               manifest.string(), "--counts", "1", "0", "0"}) ==
              0,
          "manifest fixture");
    auto m = read(manifest);
    check(m["num_clips"] == 1 && m["num_hand_clips"] == 1 &&
              m["source_fps"].is_number_float(),
          "manifest counts/types");
    auto c = m["clips"].at(0);
    check(c["id"] == "s01_abcdefgh_20_grasp" && c["sequence"] == seq &&
              c["start"] == 20 && c["stop"] == 300 && c["seconds"] == 2.333 &&
              c["object_name"] == "fixture object" &&
              c["sides"] == J::array({"right"}) && !c.contains("order"),
          "manifest clip schema and coverage");
    std::cout << "PASS generator RNG, BONES and OakInk fixtures\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
