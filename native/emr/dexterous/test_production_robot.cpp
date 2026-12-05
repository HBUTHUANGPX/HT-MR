#include "production_geometry.hpp"
#include <cassert>
#include <iostream>
using namespace htmr::emr;
int main(int argc, char **argv) {
  auto s = load_hand_robot_spec(argv[1], argv[2]);
  assert(s.name == "sharpa_wave" && s.semantic.size() == 18);
  auto invalid = s;
  invalid.parameters.capsule_radius_percentile = -1;
  invalid.urdf = "/unreadable-input-must-not-be-opened-for-invalid-parameters";
  bool rejected = false;
  try {
    derive_hand_production_geometry(invalid);
  } catch (const std::invalid_argument &) {
    rejected = true;
  } catch (const std::exception &) {
  }
  assert(rejected);
  auto g = derive_hand_production_geometry(s);
  assert(g.solver.pads.size() == 17 && g.solver.tips.size() == 5 &&
         g.centerlines.size() == 17);
  assert(g.solver.capsules.size() == 15 && g.solver.self_pairs.size() == 90 &&
         g.solver.palm_tests.size() == 10);
  assert(g.region_pad[15] == g.region_pad[16] &&
         g.region_pad[17] != g.region_pad[15]);
  for (int i = 1; i < 5; ++i)
    assert(g.abduction_sign[i] == -1);
  for (auto &c : g.centerlines)
    assert(c.size() == 17);
  DexterousHandModel m(g.solver, s.urdf.string());
  std::cout << "native robot production pads=" << g.solver.pads.size()
            << " samples=" << g.solver.pads.front().samples.size()
            << " surfaces=" << g.solver.surface.size()
            << " planes=" << g.solver.palm_planes.size() << '\n';
}
