#include "interaction_mesh.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    InteractionMeshResult keypoints;
    if (keypoints.feasibility || keypoints.feasible_frames())
      throw std::runtime_error("keypoints must preserve original null");
    keypoints.penetration_mm = {-INFINITY, 0., 100.};
    if (keypoints.feasible_frames())
      throw std::runtime_error("penetration must not imply feasibility");
    auto empty = summarize_hand_feasibility({});
    if (empty.frame_count || empty.feasible_count || !std::isnan(empty.fraction()))
      throw std::runtime_error("present empty cost log must match numpy mean NaN");
    auto mixed = summarize_hand_feasibility({true, false, true, false});
    if (mixed.feasible_count != 2 || mixed.frame_count != 4 || mixed.fraction() != .5)
      throw std::runtime_error("mixed feasibility flags");
    auto none = summarize_hand_feasibility({false, false});
    if (none.feasible_count || none.frame_count != 2 || none.fraction() != 0.)
      throw std::runtime_error("all infeasible flags");
    if (argc != 2) throw std::runtime_error("expected original cost-log fixture");
    std::ifstream in(argv[1]);
    size_t cases;
    if (!(in >> cases) || !cases) throw std::runtime_error("fixture header");
    for (size_t c = 0; c < cases; ++c) {
      size_t frames, count; double fraction;
      if (!(in >> frames >> count >> fraction)) throw std::runtime_error("fixture summary");
      std::vector<bool> flags;
      for (size_t i = 0; i < frames; ++i) {
        int flag;
        if (!(in >> flag) || (flag != 0 && flag != 1)) throw std::runtime_error("fixture flag");
        flags.push_back(flag != 0);
      }
      auto summary = summarize_hand_feasibility(flags);
      keypoints.feasibility = summary;
      if (summary.frame_count != frames || summary.feasible_count != count ||
          keypoints.feasible_frames().value() != fraction)
        throw std::runtime_error("original cost-log summary mismatch");
      std::cout << "original case " << c << " exact " << count << '/' << frames << '\n';
    }
    return 0;
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
