#include "dataset_inputs.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("OakInk original fixture required");
    nlohmann::json j;
    std::ifstream(argv[1]) >> j;
    OakInk2Primitive clip;
    clip.id = j["clip"]["id"];
    clip.sequence = j["clip"]["sequence"];
    clip.object = j["clip"]["object"];
    clip.start = j["clip"]["start"];
    clip.stop = j["clip"]["stop"];
    NativeHoiInputOptions opts;
    opts.fps = j["fps"];
    opts.contact_pad_s = j["pad_s"];
    opts.mano_models = j["mano"].get<std::string>();
    auto out = load_oakink2_hoi_input(j["root"].get<std::string>(), clip, opts);
    size_t count = 0, bad = 0;
    auto check = [&](double a, double b, const std::string &label) {
      ++count;
      if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
        if (bad++ < 12)
          std::cerr << label << " " << std::hexfloat << a << " != " << b
                    << '\n';
      }
    };
    if (out.source_frames != std::vector<int64_t>{101, 103, 105, 107} ||
        out.raw_bodies.size() != 2 || out.body)
      throw std::runtime_error("OakInk source/body semantics");
    for (int side = 0; side < 2; ++side) {
      auto &h = out.hands[side];
      auto r = j["hands"][side ? "left" : "right"];
      for (int t = 0; t < 4; ++t) {
        for (int kind = 0; kind < 2; ++kind) {
          auto pts = kind ? Points(h.world.keypoints[t].begin(),
                                   h.world.keypoints[t].end())
                          : h.world.vertices[t];
          auto expected = r[kind ? "keypoints" : "vertices"][t];
          if (pts.size() != expected.size())
            throw std::runtime_error("OakInk hand size");
          for (size_t v = 0; v < pts.size(); ++v)
            for (int d = 0; d < 3; ++d) {
              double b = expected[v][d];
              if (side && d == 0)
                b = -b;
              check(pts[v][d], b, "hand " + std::to_string(side));
            }
        }
        for (int d = 0; d < 3; ++d) {
          check(h.reposing.global_orient(t, d), r["global_orient"][t][d],
                "global_orient");
          check(h.reposing.translation(t, d), r["translation"][t][d],
                "translation");
        }
        for (int d = 0; d < 45; ++d)
          check(h.reposing.hand_pose(t, d), r["hand_pose"][t][d], "hand_pose");
      }
    }
    for (size_t t = 0; t < out.object.object_poses.size(); ++t)
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          check(out.object.object_poses[t](r, c), j["object_poses"][t][r][c],
                "object");
    for (size_t v = 0; v < out.object_mesh.vertices.size(); ++v)
      for (int d = 0; d < 3; ++d)
        check(out.object_mesh.vertices[v][d], j["object_vertices"][v][d],
              "mesh");
    auto invalid = opts;
    invalid.fps = 29;
    bool rejected = false;
    try {
      load_oakink2_hoi_input(j["root"].get<std::string>(), clip, invalid);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    if (!rejected)
      throw std::runtime_error("invalid fps accepted");
    std::cout << count << " exact comparisons, " << bad << " mismatches\n";
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
