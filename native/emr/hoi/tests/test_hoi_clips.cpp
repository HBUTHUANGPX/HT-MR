#include "hoi_clips.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unistd.h>
using namespace htmr::emr::hoi;
namespace fs = std::filesystem;
void check(bool ok) { if (!ok) throw std::runtime_error("HOI clip contract mismatch"); }
int main(int argc, char** argv) {
  check(argc == 2);
  for (const auto& text : {"grab:s1/cup_drink_1", "s1/cup_drink_1", "s1_cup_drink_1.npz"}) {
    auto e = parse_clip_id(text);
    check(e.id() == "grab:s1/cup_drink_1" && e.name() == "s1_cup_drink_1");
  }
  auto w = parse_clip_id("grab:s1/cup_drink_1@140-670.npz", {"easy"});
  check(w.id() == "grab:s1/cup_drink_1@140-670" && w.window->first == 140 && w.tags[0] == "easy");
  check(parse_clip_id("arctic_s01_box_use_01.npz").id() == "arctic:s01/box_use_01");
  check(parse_clip_id("arctic:s01/box_use_01").name() == "arctic_s01_box_use_01");
  check(parse_clip_id("humoto:seq/cup").name() == "humoto_seq_cup");
  check(parse_clip_id("humoto_seq").id() == "humoto:seq");
  auto root = fs::temp_directory_path() / ("htmr-hoi-clips-" + std::to_string(getpid()));
  fs::create_directories(root / "datasets");
  std::ofstream(root / "datasets/new.json") << R"({"clips":[{"dataset":"grab","sequence":"s1/cup_drink_1","tags":["first"],"window":[140,670]},{"dataset":"arctic","sequence":"s01/box_use_01"}],"groups":{"both":["s1_cup_drink_1","arctic:s01/box_use_01"]}})";
  std::ofstream(root / "old.json") << R"({"sequences":["s1/cup_drink_1","s2/apple_lift"]})";
  std::ofstream(root / "arctic.json") << R"({"dataset":"arctic","sequences":["s02/box_use_02"],"groups":{"use":["s02/box_use_02"]}})";
  auto entries = expand({"new", (root / "old.json").string(), "s1_cup_drink_1@0-20", "humoto_seq"}, root);
  check(entries.size() == 4 && entries[0].tags[0] == "first" && entries[0].window == w.window);
  check(entries[2].name() == "s2_apple_lift" && entries[2].tags[0] == "rigid");
  check(read_groups("new", root).at("both")[1] == "arctic_s01_box_use_01");
  check(read_groups((root / "arctic.json").string(), root).at("use")[0] == "arctic_s02_box_use_02");
  check(read_clip_entries("hoi_small17", argv[1]).size() == 17);
  for (const auto& text : {"unknown:clip", "grab:s1/clip@x-2", "grab:s1/clip@1-2-3"}) {
    bool failed = false; try { parse_clip_id(text); } catch (const std::invalid_argument&) { failed = true; }
    check(failed);
  }
  fs::remove_all(root);
  std::cout << "HOI clip ids, names, windows, lists, groups and stable deduplication: passed\n";
}
