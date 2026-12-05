// Exercise internal grouping/pair helpers from the production translation unit.
// The static library supplies the common dependencies without reloading this TU.
#include "build_hoi.cpp"
#include <stdexcept>

namespace htmr::emr::setup {
static void require(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
static HullPart slab(double x, double y) {
  Points p(2, 3);
  p << x, y, 0, x, y + 0.001, 0;
  return {p};
}
static void test_grouping() {
  require(sphere_source(Json("config:robots/body.yml")) ==
              "config:robots/body.yml",
          "string sphere source");
  Json set = {{"source", "assets:collision/body.yml"},
              {"self_collision", {{"pairs", Json::array()}}}};
  require(sphere_source(set) == "assets:collision/body.yml",
          "object sphere source");
  Json raw = {
      {"self_collision", {{"pairs", Json::array({Json::array({"a", "b"})})}}}};
  require(sphere_pairs(raw, set).empty(),
          "explicit empty named pairs override legacy pairs");
  require(sphere_pairs(raw, Json{{"source", "config:body.yml"},
                                 {"self_collision", Json::object()}})
              .empty(),
          "empty self_collision overrides legacy pairs");
  Json mirrored = {
      {"source", "config:body.yml"},
      {"self_collision",
       {{"mirror", true},
        {"pairs", Json::array({Json::array({"right_wrist", "pelvis"}),
                               Json::array({"pelvis", "left_wrist"})})}}}};
  require(sphere_pairs(raw, mirrored) ==
              Json::array({Json::array({"pelvis", "right_wrist"}),
                           Json::array({"left_wrist", "pelvis"})}),
          "pairs sorted, mirrored, de-duplicated in insertion order");
  require(sphere_pairs(raw, Json("config:body.yml")) ==
              raw["self_collision"]["pairs"],
          "string set inherits legacy pairs");
  require(sphere_pairs(raw, Json{{"source", "config:body.yml"}}) ==
              raw["self_collision"]["pairs"],
          "object without pairs inherits legacy pairs");
  require(slab_group_size(.025, .005) == 5, "default Dex5 grouping");
  require(slab_group_size(.025, .01) == 2, "Python rounds 2.5 to even");
  require(slab_group_size(.035, .01) == 4, "Python rounds 3.5 to even");
  require(slab_group_size(-.01, .005) == 1, "at least one slab per group");
  // Projection on the mounted axis must win over x order, retaining non-hulls.
  std::vector<Part> input = {slab(0, .03), SpherePart{Vec3::Zero(), .01},
                             slab(3, 0),   slab(2, .01),
                             slab(1, .02), slab(4, .04)};
  auto grouped = merge_slabs(input, Vec3::UnitY(), 2);
  require(grouped.size() == 4, "non-hull plus three adjacent hull groups");
  require(std::holds_alternative<SpherePart>(grouped[0]),
          "non-hulls precede grouped hulls");
  const auto &first = std::get<HullPart>(grouped[1]).vertices;
  require(first.rows() == 4 && first(0, 0) == 3 && first(2, 0) == 2,
          "hulls sorted along mounted axis");
  require(std::get<HullPart>(grouped[3]).vertices.rows() == 2,
          "partial final group preserved");
  // Mirrored mount axis reverses physical slab ordering.
  auto mirrored_slabs = merge_slabs(input, -Vec3::UnitY(), 2);
  require(std::get<HullPart>(mirrored_slabs[1]).vertices(0, 0) == 4,
          "mirrored mount direction");
  LinkSpheres a, b;
  a.centers.resize(1, 3);
  a.centers << 1, 2, 3;
  a.radii = Eigen::VectorXd::Constant(1, .1);
  b.centers.resize(1, 3);
  b.centers << 4, 5, 6;
  b.radii = Eigen::VectorXd::Constant(1, .2);
  append(a, b);
  require(a.radii.size() == 2 && a.centers(0, 0) == 1 && a.centers(1, 0) == 4 &&
              a.radii[1] == .2,
          "palm appends to wrist body spheres");
}
} // namespace htmr::emr::setup
int main() {
  htmr::emr::setup::test_grouping();
  std::cout << "build_hoi helper regressions passed\n";
}
