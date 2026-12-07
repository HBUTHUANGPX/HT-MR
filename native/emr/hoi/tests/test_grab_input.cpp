#include "grab_input.hpp"
#ifdef HTMR_HOI_HAND_SCENES
#include "hand_grab.hpp"
#endif
#ifdef HTMR_HOI_HAND_BINDINGS
#include "hand_input.hpp"
#endif
#include "reference_comparison.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
using Json = nlohmann::json;
struct Compare {
  umr::Cache expected;
  test::Comparison stats;
  bool formula = true;
  at::Tensor field(const std::string &k) const {
    for (auto &[n, a] : expected)
      if (n == k)
        return umr::array_tensor(a).to(at::kDouble).contiguous();
    throw std::runtime_error("missing " + k);
  }
  void values(const std::string &name, const std::vector<double> &a) {
    auto e = field(name);
    if (size_t(e.numel()) != a.size())
      throw std::runtime_error("shape mismatch " + name);
    test::Comparison s;
    for (size_t i = 0; i < a.size(); ++i) {
      double b = e.data_ptr<double>()[i];
      s.observe(a[i], b);
      stats.observe(a[i], b);
      formula &= std::isfinite(a[i]) &&
                 std::abs(a[i] - b) < 1e-12 + 1e-12 * std::abs(b);
    }
    if (s.differing_bytes)
      std::cout << name << " different_values=" << s.differing_values
                << " different_bytes=" << s.differing_bytes
                << " max_abs=" << s.max_abs << '\n';
  }
  template <class Range> void points(const std::string &name, const Range &r) {
    std::vector<double> v;
    for (auto &p : r)
      for (int d = 0; d < 3; ++d)
        v.push_back(p[d]);
    values(name, v);
  }
  template <class Range>
  void sequences(const std::string &name, const Range &r) {
    std::vector<double> v;
    for (auto &frame : r)
      for (auto &p : frame)
        for (int d = 0; d < 3; ++d)
          v.push_back(p[d]);
    values(name, v);
  }
  template <class Matrix>
  void matrix(const std::string &name, const Matrix &m) {
    std::vector<double> v;
    for (int r = 0; r < m.rows(); ++r)
      for (int c = 0; c < m.cols(); ++c)
        v.push_back(m(r, c));
    values(name, v);
  }
  template <class Range> void poses(const std::string &name, const Range &r) {
    std::vector<double> v;
    for (auto &p : r)
      for (int i = 0; i < p.rows(); ++i)
        for (int j = 0; j < p.cols(); ++j)
          v.push_back(p(i, j));
    values(name, v);
  }
  template <class Range> void scalars(const std::string &name, const Range &r) {
    values(name, std::vector<double>(r.begin(), r.end()));
  }
};
int main(int argc, char **argv) {
  try {
    if (argc < 3)
      throw std::runtime_error("usage: fixture-root body-model-root [--exact]");
    at::set_num_threads(16);
    bool exact = false, bindings = false;
    for (int arg = 3; arg < argc; ++arg) {
      std::string mode = argv[arg];
      if (mode == "--exact")
        exact = true;
      else if (mode == "--bindings")
        bindings = true;
      else
        throw std::runtime_error("unknown mode");
    }
#ifndef HTMR_HOI_HAND_BINDINGS
    if (bindings)
      throw std::runtime_error("hand binding target unavailable");
#endif
    std::filesystem::path root = argv[1];
    Json j;
    std::ifstream(root / "manifest.json") >> j;
    test::Comparison total;
    bool formula = true;
    for (auto &c : j["cases"]) {
      GrabInputOptions opt;
      opt.contact_pad_s = .01;
      std::string t = c["template"];
      opt.hand_template = t == "mean"      ? HandTemplate::Mean
                          : t == "subject" ? HandTemplate::Subject
                                           : HandTemplate::Auto;
      if (!c["window"].is_null())
        opt.window =
            std::pair<int64_t, int64_t>{c["window"][0], c["window"][1]};
      if (!c["max_frames"].is_null())
        opt.max_frames = c["max_frames"].get<size_t>();
      auto input =
          load_grab_hoi_input("s1/fixture", root, argv[2], root / "mano", opt);
      if (at::get_num_threads() != 16)
        throw std::runtime_error("GRAB loading changed global ATen threads");
#ifdef HTMR_HOI_HAND_SCENES
      const auto scenes=grab_hand_scenes(input);
      for(int side=0;side<2;++side){
        const auto& scene=scenes[side];
        if(scene.human.motion.num_frames()!=input.source_frames.size()||
           scene.contact.bodies.size()!=1||scene.contact.weights.size()!=0||
           scene.contact.kind!=htmr::emr::HandContactKind::Proximity||
           scene.contact.bodies[0].poses.size()!=input.source_frames.size())
          throw std::runtime_error("GRAB production scene dropped raw input");
        for(size_t t=0;t<input.source_frames.size();++t)
          for(size_t v=0;v<input.hands[side].vertices[t].size();++v){
            auto expected=input.hands[side].vertices[t][v];if(side)expected[0]=-expected[0];
            if((scene.human.surface.vertices[t][v]-expected).squaredNorm()!=0)
              throw std::runtime_error("GRAB production hand scene reflection");
          }
      }
#endif
      Compare check{umr::load_cache(
          root / (c["name"].get<std::string>() + "_expected.npz"))};
      for (int sd = 0; sd < 2; ++sd) {
        std::string p = sd ? "left_" : "right_";
        check.sequences(p + "vertices", input.hands[sd].vertices);
        check.sequences(p + "keypoints", input.hands[sd].keypoints);
        check.points(p + "rest_vertices", input.rest_hands[sd].vertices);
        check.points(p + "rest_keypoints", input.rest_hands[sd].keypoints);
        check.points(p + "faces", input.hands[sd].faces);
        check.scalars(p + "parts", input.hands[sd].skinning_part);
        check.matrix(p + "global_orient", input.mano_inputs[sd].global_orient);
        check.matrix(p + "hand_pose", input.mano_inputs[sd].hand_pose);
        check.matrix(p + "transl", input.mano_inputs[sd].translation);
        check.scalars(p + "label_frames", input.label_frames[sd]);
      }
      check.scalars("source_frames", input.source_frames);
      check.points("object_vertices", input.object_mesh.vertices);
      check.points("object_faces", input.object_mesh.faces);
      check.poses("object_poses", input.object.object_poses);
      check.matrix("contact", input.object_contact);
      if (c.value("table", true)) {
        if (!input.table_mesh || !input.object.table)
          throw std::runtime_error("table missing");
        check.points("table_vertices", input.table_mesh->vertices);
        check.points("table_faces", input.table_mesh->faces);
        check.poses("table_poses", input.object.table->poses);
      } else if (input.table_mesh || input.object.table)
        throw std::runtime_error("unexpected table");
#ifdef HTMR_HOI_HAND_BINDINGS
      if (bindings) {
        auto bound = grab_hand_inputs(input);
        Compare bc{umr::load_cache(
            root / (c["name"].get<std::string>() + "_bindings.npz"))};
        for (int sd = 0; sd < 2; ++sd) {
          const auto &b = bound[sd];
          const auto &s = b.surface;
          std::string pre = sd ? "left_" : "right_";
          bc.scalars(pre + "regions", s.regions);
          bc.scalars(pre + "palmar", *s.palmar);
          bc.scalars(pre + "apex", *s.apex_vertices);
          if (b.motion.num_frames() != input.source_frames.size())
            throw std::runtime_error("bound frame mismatch");
        }
        std::cout << "bindings values=" << bc.stats.compared
                  << " different_values=" << bc.stats.differing_values
                  << " different_bytes=" << bc.stats.differing_bytes
                  << " max_abs=" << bc.stats.max_abs << '\n';
        check.stats.compared += bc.stats.compared;
        check.stats.differing_values += bc.stats.differing_values;
        check.stats.differing_bytes += bc.stats.differing_bytes;
        check.stats.nonfinite += bc.stats.nonfinite;
        check.stats.max_abs = std::max(check.stats.max_abs, bc.stats.max_abs);
        check.formula &= bc.formula;
      }
#endif
      check.points("body_positions", input.body.positions);
      check.poses("body_rotations", input.body.rotations);
      formula &= check.formula;
      total.compared += check.stats.compared;
      total.differing_values += check.stats.differing_values;
      total.differing_bytes += check.stats.differing_bytes;
      total.nonfinite += check.stats.nonfinite;
      total.max_abs = std::max(total.max_abs, check.stats.max_abs);
      std::cout << c["name"] << " values=" << check.stats.compared
                << " different_values=" << check.stats.differing_values
                << " different_bytes=" << check.stats.differing_bytes
                << " max_abs=" << check.stats.max_abs << '\n';
    }
    std::cout << "TOTAL values=" << total.compared
              << " different_values=" << total.differing_values
              << " different_bytes=" << total.differing_bytes
              << " max_abs=" << total.max_abs << '\n';
    return (exact ? total.differing_bytes || total.nonfinite : !formula) ? 1
                                                                         : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
