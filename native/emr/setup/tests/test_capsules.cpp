#include "capsules.hpp"
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace htmr::emr::setup::capsule_detail;
using htmr::emr::geometry::HullPart;
using htmr::emr::geometry::Points;
using htmr::emr::geometry::Vec3;
void check(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
void check_cli(std::vector<std::string> arguments,
               const std::string &expected) {
  std::vector<char *> argv;
  for (auto &argument : arguments)
    argv.push_back(argument.data());
  std::ostringstream error;
  auto *previous = std::cerr.rdbuf(error.rdbuf());
  int status = htmr::emr::setup::capsules_main(int(argv.size()), argv.data());
  std::cerr.rdbuf(previous);
  check(status == 2 && error.str().find(expected) != std::string::npos,
        "capsule CLI validation error");
}
int main() {
  try {
    for (const char *flag :
         {"--robot", "--two-ratio", "--pair-samples", "--pair-tree-distance",
          "--two-links", "--split-axes", "--shrink-mm", "--shrink-links",
          "--out"}) {
      for (const char *next : {"--help", "-h"})
        check_cli({"capsules", flag, next},
                  std::string("missing value for ") + flag);
    }
    for (const char *flag : {"--two-ratio", "--shrink-mm"})
      for (const char *value : {"nan", "inf", "-inf"})
        check_cli({"capsules", flag, value}, "invalid finite number");
    for (const char *value : {"0", "-1"})
      check_cli({"capsules", "--robot", "unused", "--pair-samples", value},
                "--pair-samples must be positive");
    // An explicit '=' makes a flag-looking token a value, just like argparse.
    check_cli({"capsules", "--shrink-links=--help"}, "--robot is required");
    check(simplex_order({2, 1, 1, 0, 0, 0, 0}) ==
              std::array<int, 7>{3, 6, 5, 4, 1, 2, 0},
          "NumPy seven-cost argsort tie network");
    check(simplex_order({0, 0, 0, 0, 0, 0, 0}) ==
              std::array<int, 7>{0, 1, 2, 3, 4, 5, 6},
          "NumPy all-equal simplex order");
    check(std::abs(segment_distance({0, 0, 0}, {1, 0, 0}, {.5, -1, 0},
                                    {.5, 1, 0})) < 1e-14,
          "crossing segments");
    check(
        std::abs(segment_distance({0, 0, 0}, {0, 0, 0}, {1, 0, 0}, {2, 0, 0}) -
                 1) < 1e-14,
        "degenerate segment");
    check(
        std::abs(segment_distance({0, 0, 0}, {1, 0, 0}, {2, 1, 0}, {3, 1, 0}) -
                 std::sqrt(2.)) < 1e-14,
        "clamped parallel segments");
    Points box(8, 3);
    int i = 0;
    for (int x : {-1, 1})
      for (int y : {-1, 1})
        for (int z : {-1, 1})
          box.row(i++) << x * .08, y * .03, z * .12;
    // Frozen reference: htmr-oracle-env NumPy 2.5.5 / SciPy 1.18.1.
    // NumPy 1.26.4 returns +Z here; the selected pinned backend returns -Z.
    check(
        (principal_axis(box, 0) - Vec3(0, -2.5000107677673428e-16, -1)).norm() <
            1e-14,
        "raw pinned NumPy 2.5.5 gesdd principal axis sign");
    auto cap = fit_capsule(box);
    check(std::abs(volume(cap) - .00766792846929092) < 2e-9,
          "SciPy Nelder-Mead box volume");
    for (int j = 0; j < box.rows(); ++j)
      check(point_distance(box.row(j).transpose(), cap.p0, cap.p1) <=
                cap.radius + 1e-14,
            "fit contains corners");
    auto sample = surface_sample({HullPart{box}});
    auto again = surface_sample({HullPart{box}});
    check(sample.rows() == 24967, "surface sample area count plus vertices");
    check(sample == again, "PCG64 surface determinism");
    check((sample.row(0).transpose() -
           Vec3(-.07832298842878005, .03, -.06010495933565063))
                  .norm() < 1e-14,
          "NumPy weighted choice and barycentric draw order");
    check((sample.row(123).transpose() -
           Vec3(-.08, -.00912361666998979, .10527484751211524))
                  .norm() < 1e-14,
          "SciPy hull triangle ordering");
    auto two = split_two(box, sample, 0);
    check(two.size() == 2, "two means returns two capsules");
    for (int j = 0; j < sample.rows(); ++j) {
      Vec3 p = sample.row(j).transpose();
      check(std::min(point_distance(p, two[0].p0, two[0].p1) - two[0].radius,
                     point_distance(p, two[1].p0, two[1].p1) - two[1].radius) <
                1e-13,
            "two capsule growth covers all samples");
    }
    auto full = fit_link({HullPart{box}}, true, {0}, 0, .8);
    auto shrunk = fit_link({HullPart{box}}, true, {0}, 1, .8);
    check(full.first.size() == 2 && full.second["forced_two"] == true,
          "forced two report");
    for (int k = 0; k < 2; ++k)
      check(std::abs(shrunk.first[k].radius - .7 * full.first[k].radius) <
                1e-14,
            "shrink capped at thirty percent");
    check(full.second["max_outside_mm"].get<double>() == 0, "coverage report");

    // Exact compiled G1 shoulder vertices: preserves symmetry-breaking low
    // bits.
    Points shoulder(64, 3);
    shoulder << -0.025, 0.04295474210071495, -0.03999999999999993, -0.025,
        0.04875067722025279, -0.038847116824193756, -0.025000000000000005,
        0.054210328721652636, -0.03658565512648331, -0.025000000000000005,
        0.059123885259523536, -0.033302521611669265, -0.025000000000000005,
        0.06330252161166935, -0.029123885259523447, -0.025000000000000005,
        0.0665856551264834, -0.024210328721652553, -0.025000000000000005,
        0.06884711682419385, -0.0187506772202527, -0.025000000000000005,
        0.07000000000000002, -0.012954742100714865, -0.02500000000000001,
        0.07000000000000002, -0.007045257899285005, -0.02500000000000001,
        0.06884711682419385, -0.001249322779747172, -0.02500000000000001,
        0.0665856551264834, 0.004210328721652685, -0.02500000000000001,
        0.06330252161166935, 0.009123885259523576, -0.02500000000000001,
        0.059123885259523536, 0.013302521611669399, -0.025000000000000012,
        0.05421032872165264, 0.01658565512648344, -0.025000000000000012,
        0.048750677220252794, 0.01884711682419389, -0.025000000000000012,
        0.042954742100714954, 0.02000000000000006, -0.025000000000000012,
        0.037045257899285096, 0.020000000000000066, -0.025000000000000012,
        0.031249322779747263, 0.01884711682419389, -0.025000000000000012,
        0.025789671278347408, 0.01658565512648344, -0.025000000000000012,
        0.020876114740476515, 0.013302521611669402, -0.02500000000000001,
        0.016697478388330696, 0.009123885259523594, -0.02500000000000001,
        0.01341434487351665, 0.00421032872165269, -0.02500000000000001,
        0.011152883175806198, -0.0012493227797471633, -0.02500000000000001,
        0.010000000000000023, -0.007045257899285009, -0.02500000000000001,
        0.010000000000000023, -0.012954742100714844, -0.025000000000000005,
        0.011152883175806195, -0.01875067722025269, -0.025000000000000005,
        0.013414344873516646, -0.024210328721652546, -0.025000000000000005,
        0.016697478388330692, -0.029123885259523453, -0.025000000000000005,
        0.020876114740476494, -0.03330252161166926, -0.025000000000000005,
        0.025789671278347394, -0.036585655126483305, -0.025000000000000005,
        0.03124932277974725, -0.038847116824193756, -0.025,
        0.037045257899285096, -0.03999999999999993, 0.025000000000000012,
        0.04295474210071495, -0.039999999999999925, 0.025000000000000012,
        0.04875067722025279, -0.03884711682419375, 0.025000000000000012,
        0.054210328721652636, -0.036585655126483305, 0.025000000000000012,
        0.059123885259523536, -0.03330252161166926, 0.02500000000000001,
        0.06330252161166935, -0.02912388525952344, 0.02500000000000001,
        0.0665856551264834, -0.02421032872165255, 0.02500000000000001,
        0.06884711682419385, -0.018750677220252695, 0.02500000000000001,
        0.07000000000000002, -0.012954742100714862, 0.02500000000000001,
        0.07000000000000002, -0.007045257899285002, 0.025000000000000005,
        0.06884711682419385, -0.0012493227797471685, 0.025000000000000005,
        0.0665856551264834, 0.004210328721652688, 0.025000000000000005,
        0.06330252161166935, 0.009123885259523583, 0.025000000000000005,
        0.059123885259523536, 0.013302521611669406, 0.025000000000000005,
        0.05421032872165264, 0.016585655126483446, 0.025000000000000005,
        0.048750677220252794, 0.018847116824193898, 0.025, 0.042954742100714954,
        0.020000000000000066, 0.025, 0.037045257899285096, 0.020000000000000073,
        0.025, 0.031249322779747263, 0.018847116824193898, 0.025000000000000005,
        0.025789671278347408, 0.016585655126483446, 0.025000000000000005,
        0.020876114740476515, 0.013302521611669409, 0.025000000000000005,
        0.016697478388330696, 0.0091238852595236, 0.025000000000000005,
        0.01341434487351665, 0.0042103287216526935, 0.025000000000000005,
        0.011152883175806198, -0.0012493227797471598, 0.025000000000000005,
        0.010000000000000023, -0.007045257899285006, 0.02500000000000001,
        0.010000000000000023, -0.012954742100714841, 0.02500000000000001,
        0.011152883175806195, -0.018750677220252688, 0.02500000000000001,
        0.013414344873516646, -0.024210328721652543, 0.02500000000000001,
        0.016697478388330692, -0.029123885259523447, 0.02500000000000001,
        0.020876114740476494, -0.03330252161166925, 0.025000000000000012,
        0.025789671278347394, -0.0365856551264833, 0.025000000000000012,
        0.03124932277974725, -0.03884711682419375, 0.025000000000000012,
        0.037045257899285096, -0.039999999999999925;
    auto shoulder_one = fit_capsule(shoulder);
    check(shoulder_one.p0 == Vec3(-0.01365330470208758, 0.039999916639491706,
                                  -0.010000088284146013) &&
              shoulder_one.p1 == Vec3(0.013661171722395914, 0.03999696429703149,
                                      -0.009999393343084171) &&
              shoulder_one.radius == 0.03221001859546474,
          "bitwise frozen shoulder fit after BLAS projection and NumPy simplex "
          "ordering");
    auto shoulder_fit = fit_link({HullPart{shoulder}}, false, {0}, .005, .8);
    check(shoulder_fit.second["volume_one_l"] == .229 &&
              shoulder_fit.second["volume_two_l"] == .3173 &&
              shoulder_fit.second["volume_over_hulls"] == 1.043,
          "frozen shoulder Nelder-Mead and split volume parity");
    const char *xml = R"(<mujoco><worldbody><body name="root"><freejoint/>
 <geom type="sphere" size=".01" mass="1"/>
 <body name="a"><joint name="a_hinge" type="hinge" axis="0 0 1" range="-57.29577951308232 57.29577951308232"/><geom type="sphere" size=".02"/></body>
 <body name="b" pos="1 0 0"><joint name="b_hinge" type="hinge" axis="0 0 1" range="-57.29577951308232 57.29577951308232"/><geom type="sphere" size=".02"/></body>
 <body name="c" pos=".015 0 0"><geom type="sphere" size=".02"/></body>
 </body></worldbody></mujoco>)";
    char error[1024] = {};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(xml, nullptr, error, sizeof(error)), mj_deleteSpec);
    check(bool(spec), error);
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_compile(spec.get(), nullptr), mj_deleteModel);
    check(bool(model), "compile real MuJoCo pair fixture");
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(
        mj_makeData(model.get()), mj_deleteData);
    check(bool(data), "allocate real MuJoCo data");
    std::set<int> geoms;
    for (int g = 0; g < model->ngeom; ++g)
      geoms.insert(g);
    CapsuleMap fixture_caps;
    for (const char *name : {"a", "b", "c"})
      fixture_caps[name] = {{Vec3::Zero(), Vec3::Zero(), .75}};
    for (int invalid : {0, -1}) {
      bool threw = false;
      try {
        false_contact_pairs(*model, *data, geoms, fixture_caps, {}, invalid, 2);
      } catch (const std::invalid_argument &) {
        threw = true;
      }
      check(threw, "nonpositive pair sample count rejected before filtering");
    }
    auto pair_result = false_contact_pairs(*model, *data, geoms, fixture_caps,
                                           {{"a", "b"}, {"a", "c"}}, 128, 2);
    check(pair_result.first ==
              htmr::emr::geometry::Json::array(
                  {htmr::emr::geometry::Json::array({"a", "b"})}),
          "exclude actual false contacts, retain true geometry contact");
    check(pair_result.second["a / b"]["capsule_overlap"] == 1. &&
              pair_result.second["a / b"]["geometry_overlap"] == 0.,
          "MuJoCo separated geometry report");
    check(pair_result.second["a / c"]["geometry_overlap"] == 1.,
          "MuJoCo overlapping geometry report");
    int aj = mj_name2id(model.get(), mjOBJ_JOINT, "a_hinge"),
        bj = mj_name2id(model.get(), mjOBJ_JOINT, "b_hinge");
    check(aj >= 0 && bj >= 0, "fixture hinge lookup");
    check(std::abs(data->qpos[model->jnt_qposadr[aj]] - (-.6748605504933636)) <
              1e-14,
          "PCG64 uniform draws continue across link pairs");
    check(data->qpos[model->jnt_qposadr[bj]] ==
              model->qpos0[model->jnt_qposadr[bj]],
          "reset unrelated joints to qpos0 each pose");
    check(false_contact_pairs(*model, *data, geoms, fixture_caps, {{"a", "b"}},
                              10, 1)
              .second.empty(),
          "tree distance filter");
    std::cout << "capsule distance, SciPy fit, PCG64 sampling, two means, "
                 "coverage, shrink and real MuJoCo pair checks passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
