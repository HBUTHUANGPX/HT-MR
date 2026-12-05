#include "bench_output.hpp"
#include "umr/unicode.hpp"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace htmr::emr;
using V = umr::Value;
namespace {
void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
const V& at(const V& v, const std::string& key) {
  const auto* p = v.find(key);
  if (!p) throw std::runtime_error("missing JSON member " + key);
  return *p;
}
const umr::Array& array(const umr::Cache& cache, const std::string& key) {
  for (const auto& p : cache) if (p.first == key) return p.second;
  throw std::runtime_error("missing array " + key);
}
V row(const std::string& side) {
  V r = umr::parse_json(R"({"clip":"clip","sequence":"seq","side":"right","frames":2,"hand_template":"subject","settings_key":"key","settings":{"discard":true}})");
  r.set("side", V::string(side));
  r.set("clip", V::string(side == "left" ? "clip_left" : "clip"));
  return r;
}
HandBenchMethod method() {
  HandBenchMethod m;
  m.name = "contact_frax";
  m.result.q = Eigen::MatrixXd::Zero(2, 7);
  m.result.q(1, 0) = .125;
  m.result.q_raw = m.result.q.array() + 1;
  m.result.q_init = m.result.q.array() + 2;
  m.left_robot = m.result.q.array() + 3;
  m.result.solve_seconds = .5;
  m.seconds = .75;
  m.metrics.emplace();
  auto& metrics = *m.metrics;
  metrics.num_frames = 2;
  metrics.frame_has_anchor = {true, false};
  metrics.options.name = "clip";
  metrics.penetration_source = "mesh";
  metrics.penetration_mm = std::vector<double>{1, 3};
  metrics.penetration_shell_mm = std::vector<double>{1, 3};
  HandAnchorMetric r;
  r.frame = 0; r.pad = 2; r.pad_link = "pad_\xe6\x89\x8b";
  r.regions = {"index_distal"}; r.finger = "index";
  r.force = 4; r.gap_mm = .5;
  r.established = r.established_grouped = r.established_sentence = true;
  r.correct_region = r.correct_pad = r.in_cone = true;
  metrics.records = {r};
  m.info = umr::parse_json(R"({"timing":{"solve_s":0.25,"prior_solve_s":0.125},"diagnostics":{"contact_rate_raw":0.5,"custom":42},"q_raw":"discard","q_init":"discard","_state":"discard"})");
  return m;
}
}

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("usage: test_bench_output SCRATCH_DIR");
    const std::filesystem::path dir(argv[1]);
    std::filesystem::create_directories(dir);
    auto m = method();
    HandBenchMethod empty = m;
    empty.name = "interaction_mesh";
    empty.metrics->records.clear();
    empty.metrics->frame_has_anchor = {false, false};
    empty.metrics->penetration_mm.reset();
    empty.metrics->penetration_shell_mm.reset();
    const std::vector<HandBenchMethod> methods{m, empty};
    HandAnchors anchors(2);
    auto meta = umr::parse_json(R"({"note":"手","number":0.000001,"hand_template":"subject"})");
    auto arrays = make_hand_bench_clip_arrays(methods, anchors, 30, meta);
    check(arrays.size() == 60, "complete two-method NPZ schema");
    check(array(arrays, "q_contact_frax").shape == std::vector<size_t>({2, 7}), "q shape");
    check(array(arrays, "q_contact_frax_raw").dtype == "<f8", "raw q dtype");
    check(array(arrays, "q_contact_frax_left_robot").dtype == "<f8", "left q preserved");
    check(array(arrays, "metrics_interaction_mesh_records_frame").dtype == "<i8", "empty integer dtype");
    check(array(arrays, "metrics_interaction_mesh_records_established").dtype == "|b1", "empty bool dtype");
    check(array(arrays, "metrics_interaction_mesh_records_force").dtype == "<f8", "empty float dtype");
    const std::string expected_meta = R"({"note": "\u624b", "number": 1e-06, "hand_template": "subject", "methods": ["contact_frax", "interaction_mesh"]})";
    check(umr::unicode_scalar_text(array(arrays, "meta")) == expected_meta, "Python JSON spacing/unicode/float representation");
    check(array(arrays, "meta").dtype == "<U" + std::to_string(expected_meta.size()), "Unicode scalar dtype width");
    auto decoded = hand_metrics_from_npz(arrays, "metrics_contact_frax_");
    check(decoded.records.at(0).pad_link == "pad_\xe6\x89\x8b" && decoded.records[0].force == 4, "typed metric decode");
    check(decoded.penetration_mm->at(1) == 3 && decoded.options.name == "clip", "metric metadata and penetration");
    const auto metric_info = umr::parse_json(umr::unicode_scalar_text(array(arrays, "metrics_contact_frax_info")));
    check(at(metric_info, "name").text == "clip" && at(metric_info, "meta").entries.size() == 2 &&
          !at(metric_info, "meta").find("mode") && !at(metric_info, "meta").find("name"), "original metric metadata schema");
    auto r = save_hand_bench_clip(dir / "clip.npz", dir / "clip.json", methods,
                                 anchors, 30, meta, V::object(), row("right"));
    const auto& mi = at(at(r, "methods"), "contact_frax");
    check(at(mi, "fps").real == 8 && at(mi, "solve_seconds").real == .25, "caller timing used for FPS");
    check(at(at(mi, "timing"), "seconds_per_frame").real == .0625, "original timing excludes prior from seconds_per_frame");
    check(at(at(mi, "timing"), "prior_solve_s").real == .125, "measured prior timing preserved");
    check(at(at(mi, "diagnostics"), "custom").text == "42", "diagnostic passthrough");
    check(!mi.find("q_raw") && !mi.find("q_init") && !mi.find("_state"), "transient state excluded");
    auto kp = empty;
    kp.info = umr::parse_json(R"({"object_info":{"kind":"mesh","parts":{"parts":3,"planes_per_part_max":12,"reduction_error_mm_max":0.0}},"diagnostics":{"stage2_capped_frac":0.5}})");
    const auto kpi = hand_bench_method_info(kp);
    check(at(at(kpi, "diagnostics"), "object_parts").text == "3", "keypoint count from original nested parts key");
    for (const auto* key : {"prep_s", "topology_s", "compile_s", "scan_s", "filter_s", "solve_s", "fps", "total_s"})
      check(at(at(kpi, "timing"), key).kind == V::Kind::Float, "keypoint timing is numeric");
    auto pair = m;
    const auto pair_report = umr::parse_json(R"({"rounds":2,"rounds_done":1,"margin_mm":2.0,"weight":100.0,"shared_program":true,"window":true,"window_pad":2,"window_slack_mm":1.0,"window_rounds":[{"window_frames":1,"ranges":[[0,1]],"right":{"frames_solved":1,"segments":1,"unsettled":0},"left":{"frames_solved":1,"segments":1,"unsettled":0}}]})");
    pair.info.find("diagnostics")->set("pair_solve", pair_report);
    const auto pair_info = hand_bench_method_info(pair);
    check(at(at(pair_info, "diagnostics"), "pair_solve").json() == pair_report.json(), "pair report schema retained unchanged");
    auto hit = load_hand_bench_clip(dir / "clip.npz", dir / "clip.json", "key", {"contact_frax"}, "subject");
    check(bool(hit) && hit->metrics.size() == 1, "resume method subset accepted");
    check(!load_hand_bench_clip(dir / "clip.npz", dir / "clip.json", "wrong", {"contact_frax"}), "settings key rejected");
    check(!load_hand_bench_clip(dir / "clip.npz", dir / "clip.json", "key", {"contact_frax"}, "mean"), "template mismatch rejected");
    check(!load_hand_bench_clip(dir / "clip.npz", dir / "clip.json", "key", {"missing"}), "missing method rejected");
    auto l = make_hand_bench_clip_row(row("left"), methods);
    HandBenchSummaryOptions opts;
    opts.methods = {"contact_frax"}; opts.sides = {"right", "left"}; opts.pair_rounds = 2;
    HandBenchGaps gaps;
    Eigen::VectorXd g(2); g << -6, 2; gaps["contact_frax"] = {g};
    const auto summary = make_hand_bench_summary({r, l}, {{"contact_frax", {*m.metrics, *m.metrics}}}, opts, gaps);
    check(hand_bench_trajectory_frames({r, l}) == 2, "paired frame counting");
    check(at(at(summary.payload, "fps"), "contact_frax").real == 4, "two-hand solve time FPS");
    check(!at(at(summary.payload, "results"), "contact_frax").find("per_clip"), "aggregate excludes per_clip");
    check(!at(summary.payload, "clips").items[0].find("settings"), "clip settings omitted in summary");
    check(summary.markdown.find("| Contact rate (%) ↑ | 100.0 |") != std::string::npos, "original ROWS formatting");
    check(summary.markdown.find("CARD + frax right | CARD + frax left") != std::string::npos, "per-hand table");
    check(summary.markdown.find("frames with overlap 50.0%, overlap > 5 mm 50.0%, deepest 6.0 mm (collision capsules; two-hand solve, 2 rounds).") != std::string::npos, "hand gap summary");
    const auto empty_summary = make_hand_bench_summary({}, {{"contact_frax", {}}}, opts);
    check(empty_summary.markdown.find("| Contact rate (%) ↑ | – |") != std::string::npos, "undefined rates shown as dash");
    check(at(at(empty_summary.payload, "results"), "contact_frax").find("contact_rate")->kind == V::Kind::Null, "nonfinite JSON becomes null");
    auto human_empty = hand_bench_human_eq18({}, {});
    check(human_empty.entries.size() == 3 && at(human_empty, "human_pen_mm_median").kind == V::Kind::Null,
          "human Eq18 empty geometry keeps original three null medians");
    HandMesh cube;
    cube.vertices = {{-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},
                     {-1,-1,1},{1,-1,1},{1,1,1},{-1,1,1}};
    cube.faces = {{0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,1,5},{0,5,4},
                  {1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7}};
    auto human = hand_bench_human_eq18({{{0,0,0}}, {{2,0,0}}}, {{cube,{}}}, {},
                                     std::vector<bool>{true,false});
    check(at(human, "human_pen_mm_median").real == 1000 &&
          at(human, "human_pen_mm_max_shell").real == 1000 &&
          !human.find("human_pen_mm_max_cavity"), "human Eq18 true-mesh depths and optional cavity keys");
    save_hand_bench_summary(dir / "summary.json", dir / "summary.md", summary);
    std::ofstream(dir / "clip.json") << "{";
    check(!load_hand_bench_clip(dir / "clip.npz", dir / "clip.json", "key", {"contact_frax"}), "corrupt JSON is cache miss");
    std::cout << "bench output schema, resume, and summary checks passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
