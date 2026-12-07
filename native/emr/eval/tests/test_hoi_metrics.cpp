#include "hoi_metrics.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
using namespace htmr::emr::eval::hoi_eval;
namespace {
void require(bool p, const char *message) {
  if (!p)
    throw std::runtime_error(message);
}
void close(double a, double b, double tolerance = 1e-9) {
  if (!std::isfinite(a) || std::abs(a - b) > tolerance)
    throw std::runtime_error("metric mismatch: " + std::to_string(a) +
                             " != " + std::to_string(b));
}
void masks() {
  HandAnchors anchors(9);
  anchors[3][0].active = true;
  anchors[3][5].active = true;
  anchors[6][0].force = 100.; // Force alone is not activity.
  auto contact = anchor_contact_frames(anchors);
  require(contact == std::vector<unsigned char>({0, 0, 0, 1, 0, 0, 0, 0, 0}),
          "contact must use active.any(1), not force or anchor count");
  std::vector<bool> mapped(9, false);
  require(eq18_contact_frames(anchors, mapped, false) == contact,
          "articulated Eq18 must retain active regions without a robot pad");
  require(eq18_contact_frames(anchors, mapped, true) ==
              std::vector<unsigned char>(9, 0),
          "rigid Eq18 uses mapped pad frames");
  mapped[3] = true;
  require(eq18_contact_frames(anchors, mapped, true) == contact,
          "rigid mapped activity retained");
  auto free = free_contact_frames(contact, 2);
  require(free == std::vector<unsigned char>({1, 0, 0, 0, 0, 0, 1, 1, 1}),
          "symmetric free-frame dilation");
  // Selection occurs AFTER dilation: the active frame itself need not be
  // selected.
  require(!free[1] && !free[5] && free[6],
          "subsampled frames retain neighboring full-clip contacts");
  require(free_contact_frames(contact, 0)[3] == 0,
          "zero margin excludes contact");
  bool threw = false;
  try {
    free_contact_frames(contact, -1);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  require(threw, "negative margin rejected");
}
HandObjectBody triangle(double x, double size) {
  HandObjectBody b;
  b.mesh.vertices = {{x, 0, 0}, {x + size, 0, 0}, {x, size, 0}};
  b.mesh.faces = {{0, 1, 2}};
  b.poses = {Eigen::Matrix4d::Identity()};
  return b;
}
// Expectations independently checked against original hoi._contact_f1.
void f1() {
  // Two independent triangles with a 1:4 area ratio. Both are human contact;
  // the robot contacts only the small one. F1=2/(2+4)=1/3, not a vertex-count
  // 2/3.
  auto a = triangle(0, 1), b = triangle(10, 2);
  HandPoints human = a.mesh.vertices;
  human.insert(human.end(), b.mesh.vertices.begin(), b.mesh.vertices.end());
  std::vector<Eigen::Vector3i> faces{{0, 1, 2}, {3, 4, 5}};
  std::vector<int> human_parts(6, 1), robot_parts(3, 1);
  close(contact_f1({a.mesh.vertices}, robot_parts, {human}, faces, human_parts,
                   {a, b}, .01)
            .get<double>(),
        1. / 3.);
  close(contact_f1({human}, std::vector<int>(6, 1), {human}, faces, human_parts,
                   {a, b}, .01)
            .get<double>(),
        1.);
  close(contact_f1({human}, std::vector<int>(6, 2), {human}, faces, human_parts,
                   {a, b}, .01)
            .get<double>(),
        0.);
  // Additional wrong-finger contact at the same locations is false positive.
  HandPoints duplicate = human;
  duplicate.insert(duplicate.end(), human.begin(), human.end());
  std::vector<int> labels(6, 1);
  labels.insert(labels.end(), 6, 2);
  close(
      contact_f1({duplicate}, labels, {human}, faces, human_parts, {a, b}, .01)
          .get<double>(),
      2. / 3.);
  require(contact_f1({human}, std::vector<int>(6, 1), {human}, faces, {},
                     {a, b}, .01)
              .is_null(),
          "missing MANO labels is unavailable F1");
  HandPoints far = human;
  for (auto &v : far)
    v.z() += 1.;
  require(contact_f1({human}, std::vector<int>(6, 1), {far}, faces, human_parts,
                     {a, b}, .01)
              .is_null(),
          "no human contact must be null, not zero");
  // Original trimesh picks the slightly farther face with the better normal
  // when squared distances differ by less than 1e-8 (here F1 is 1, not 0).
  HandPoints tie{{-1, -1, 0},        {2, -1, 0},        {-1, 2, 0},
                 {-1, -1, -.000001}, {2, -1, -.000001}, {-1, 2, -.000001}};
  HandObjectBody probe = triangle(0, .1);
  for (auto &v : probe.mesh.vertices)
    v.z() = .001;
  close(contact_f1({probe.mesh.vertices}, {2, 2, 2}, {tie},
                   {{0, 2, 1}, {3, 4, 5}}, {1, 1, 1, 2, 2, 2}, {probe}, .002)
            .get<double>(),
        1.);
  // A near-tied face outside the nearest-vertex query box must not vote.
  // Original trimesh returns face 0 at every vertex, despite face 1's better
  // normal.
  HandPoints bounded{{0, 0, 0},        {1, 0, 0},        {0, 1, 0},
                     {0, 0, -.000001}, {1, 0, -.000001}, {0, 1, -.000001}};
  HandObjectBody tiny = triangle(0, 1e-8);
  for (auto &v : tiny.mesh.vertices)
    v.z() = .001;
  close(contact_f1({tiny.mesh.vertices}, {1, 1, 1}, {bounded},
                   {{0, 2, 1}, {3, 4, 5}}, {1, 1, 1, 2, 2, 2}, {tiny}, .002)
            .get<double>(),
        1.);
  // Collapsed AB must project onto AC without dividing by zero.
  HandPoints collapsed{{0, 0, 0}, {0, 0, 0}, {0, 1, 0}};
  HandObjectBody segment_probe = triangle(0, .0001);
  for (auto &v : segment_probe.mesh.vertices) {
    v.y() += .5;
    v.z() = .001;
  }
  // The full reference first culls by tau + max first-edge length. With
  // only collapsed AB this is .002, so the mid-segment probes never reach
  // triangle projection and F1 is unavailable (confirmed by _contact_f1).
  require(contact_f1({segment_probe.mesh.vertices}, {1, 1, 1}, {collapsed},
                     {{0, 1, 2}}, {1, 1, 1}, {segment_probe}, .002)
              .is_null(),
          "collapsed-only mesh is culled before projection");
  // A distant regular face supplies a nonzero culling radius without changing
  // the nearest face. Full original _contact_f1 returns 1.0 for this fixture.
  collapsed.insert(collapsed.end(), {{10, 0, 0}, {11, 0, 0}, {10, 1, 0}});
  auto segment_f1 = contact_f1({segment_probe.mesh.vertices}, {1, 1, 1},
                               {collapsed}, {{0, 1, 2}, {3, 4, 5}},
                               {1, 1, 1, 1, 1, 1}, {segment_probe}, .002);
  require(segment_f1.is_number(),
          "collapsed-edge projection F1 must be available");
  close(segment_f1.get<double>(), 1.);
  bool invalid = false;
  try {
    contact_f1({human}, std::vector<int>(6, 1), {human}, {{0, 1, 99}},
               human_parts, {a, b}, .01);
  } catch (const std::invalid_argument &) {
    invalid = true;
  }
  require(invalid, "invalid human topology rejected before indexing");
  // Strict robot nearest-neighbor radius versus inclusive human triangle
  // radius.
  auto obj = triangle(0, 1);
  HandPoints boundary = obj.mesh.vertices;
  for (auto &v : boundary)
    v.z() = .125;
  close(contact_f1({boundary}, {1, 1, 1}, {obj.mesh.vertices}, obj.mesh.faces,
                   {1, 1, 1}, {obj}, .125)
            .get<double>(),
        0.);
}
void shape() {
  HandKeypoints hand;
  hand[0] = Eigen::Vector3d::Zero();
  for (int f = 0; f < 5; ++f)
    for (int j = 0; j < 4; ++j)
      hand[1 + 4 * f + j] =
          Eigen::Vector3d((f - 2) * .02, .03 + j * .018, .001 * f * j);
  auto identical = hand_shape_errors({hand}, {hand});
  for (auto k : {"e_dir", "e_key", "e_dist", "rot", "pos"})
    close(identical[k][0].get<double>(), 0, 2e-6);
  Eigen::Matrix3d R =
      Eigen::AngleAxisd(.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Eigen::Vector3d shift(.1, -.2, .3);
  HandKeypoints moved;
  for (int j = 0; j < 21; ++j)
    moved[j] = R * hand[j] + shift;
  // Original hand_shape_errors: rot=28.647889756541154, pos=369.69548803207414.
  auto e = hand_shape_errors({moved}, {hand});
  for (auto k : {"e_dir", "e_key", "e_dist"})
    close(e[k][0].get<double>(), 0, 2e-6);
  close(e["rot"][0].get<double>(), .5 * 180 / std::acos(-1), 1e-8);
  Eigen::Vector3d c = Eigen::Vector3d::Zero();
  for (int j : {5, 9, 13, 17})
    c += hand[j];
  c /= 4;
  close(e["pos"][0].get<double>(), 1000 * (R * c + shift - c).norm());
  HandKeypoints scaled = hand;
  for (auto &v : scaled)
    v *= 2;
  auto scale = hand_shape_errors({scaled}, {hand});
  close(scale["e_key"][0].get<double>(), 0, 1e-8);
  require(scale["e_dist"][0].get<double>() > 0,
          "pinch distances retain metric scale");
}
void guard() {
  Json th = {{"contact_delta_mm", {2, 5}},
             {"contact_pen_mm", {{2, 3}, {5, 2}}}};
  Json row = {{"right_contact2", 100.},
              {"right_n_est_2_3", 7},
              {"right_wrist_pos_obj_worst_frame", 4},
              {"hands_palm_height_absdiff_median", .5},
              {"right_wrist_rot_obj", 12.},
              {"right_anchor_frames", 9},
              {"hands_within10", 88.},
              {"obj_place_pos_mean", 3.}};
  auto unchanged = row;
  guard_object_scale(unchanged, th, "fixture", 1. + .5e-6);
  require(unchanged == row, "unit scale tolerance leaves schema untouched");
  auto allowed = row;
  guard_object_scale(allowed, th, "fixture", 1.2, true);
  require(allowed["right_contact2"] == 100. &&
              allowed["object_scale_not_1"] == true,
          "explicit scaled opt-in retains values and flag");
  guard_object_scale(row, th, "fixture", 1.2);
  for (auto k :
       {"right_contact2", "right_n_est_2_3", "right_wrist_pos_obj_worst_frame",
        "hands_palm_height_absdiff_median"})
    require(row[k].is_null(), "human-scene scale guard");
  require(row["right_wrist_rot_obj"] == 12. &&
              row["right_anchor_frames"] == 9 && row["hands_within10"] == 88. &&
              row["obj_place_pos_mean"] == 3.,
          "scale-free and robot-scene rows retained");
  require(!row.contains("left_contact2"),
          "guard must not invent absent fields");
}
} // namespace
int main() {
  try {
    masks();
    f1();
    shape();
    guard();
    std::cout << "HOI metric regression cases passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
