// Link htmr-emr-evaluation. Fixture comes from
// generate_hoi_humoto_input_oracle.cpp.
#include "hoi_humoto_input.hpp"
#include "hoi_reports.hpp"
#include <ATen/Parallel.h>
#include <cmath>
#include <fstream>
#include <iostream>
using namespace htmr::emr::eval::hoi_eval;
namespace {
void need(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
void close(double a, double b, const std::string &why, double tol = 1e-7) {
  need(std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tol,
       why + ": " + std::to_string(a) + " vs " + std::to_string(b));
}
} // namespace
int main(int argc, char **argv) try {
  need(argc == 2, "usage: htmr-test-emr-hoi-humoto oracle.json");
  at::set_num_threads(1);
  std::ifstream file(argv[1]);
  need(bool(file), "oracle missing");
  Json root;
  file >> root;
  need(root.at("schema") == 1, "oracle schema");
  for (const auto &c : root.at("cases")) {
    HumotoMetricInputOptions o;
    o.converted_root = root.at("converted_root").get<std::string>();
    o.body_models = root.at("body_models").get<std::string>();
    o.mano_models = root.at("mano_models").get<std::string>();
    if (!c.at("window").is_null())
      o.window = {
          {c["window"][0].get<int64_t>(), c["window"][1].get<int64_t>()}};
    if (!c.at("max_frames").is_null())
      o.max_frames = c["max_frames"].get<size_t>();
    auto got = load_humoto_metric_input(root.at("sequence"), o);
    const auto &in = got.input;
    need(in.source_frames == c.at("source_frames").get<std::vector<int64_t>>(),
         "source crop");
    auto meta = from_value(in.meta);
    need(meta.at("object") == c.at("object"), "object selection");
    need(meta.at("object_open_cavity") == c.at("object_open_cavity"),
         "cavity flag");
    close(in.body.fps, c.at("fps"), "converted fps", 0);
    const size_t T = in.source_frames.size(), J = in.body.joint_names.size();
    for (size_t t = 0; t < T; ++t) {
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          close(in.object.object_poses[t](i, j), c["object_poses"][t][i][j],
                "object pose");
      for (size_t k = 0; k < J; ++k)
        for (int i = 0; i < 3; ++i) {
          close(in.body.positions[t * J + k][i], c["body_positions"][t][k][i],
                "body position");
          for (int j = 0; j < 3; ++j)
            close(in.body.rotations[t * J + k](i, j),
                  c["body_rotations"][t][k][i][j], "body rotation");
        }
    }
    for (int s = 0; s < 2; ++s) {
      const auto &h = c["hands"][s ? "left" : "right"];
      const auto &dex = *got.dexterous[s];
      need(from_value(dex.metadata).at("anchor_extraction_frames") ==
               h.at("anchor_extraction_frames"),
           "extract before truncation");
      for (size_t t = 0; t < T; ++t) {
        need(in.hands[s].vertices[t].size() == h["vertices"][t].size(),
             "vertex count");
        for (size_t v = 0; v < in.hands[s].vertices[t].size(); ++v)
          for (int k = 0; k < 3; ++k)
            close(in.hands[s].vertices[t][v][k], h["vertices"][t][v][k],
                  "hand vertex");
        for (size_t v = 0; v < 21; ++v)
          for (int k = 0; k < 3; ++k)
            close(in.hands[s].keypoints[t][v][k], h["keypoints"][t][v][k],
                  "hand keypoint");
        need(dex.grading_anchors[t].size() == h["active"][t].size(),
             "anchor count");
        for (size_t r = 0; r < dex.grading_anchors[t].size(); ++r) {
          const auto &a = dex.grading_anchors[t][r];
          need(a.active == h["active"][t][r].get<bool>(), "anchor activity");
          close(a.force, h["F"][t][r], "anchor force");
          for (int k = 0; k < 3; ++k) {
            close(a.point[k], h["c"][t][r][k], "anchor point");
            close(a.direction[k], h["d"][t][r][k], "anchor direction");
          }
        }
      }
    }
    std::cout << c.at("name").get<std::string>() << ": passed\n";
  }
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
